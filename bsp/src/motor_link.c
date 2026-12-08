//
// Created by liangzihao on 2026/12/2.
//
#include <string.h>
#include "../inc/motor_link.h"
#include "../../bsp/inc/pi_link.h"
extern DMA_HandleTypeDef hdma_usart1_rx;
extern DMA_HandleTypeDef hdma_usart1_tx;
/* 发送缓冲：本模块私有。调用方的 __IO static cmd[] 发完立刻可改，不会出现"边发边改"。 */
static uint8_t s_tx[ML_FRAME_MAX];
/* 接收队列：ISR 写，主循环读 */
static ml_frame_t       s_queue[ML_QUEUE_DEPTH];
static volatile uint8_t s_head;   /* 写指针 */
static volatile uint8_t s_tail;   /* 读指针 */
static volatile uint8_t s_count;  /* 队列内帧数 */
static volatile uint32_t s_seq;
static ml_stats_t s_stat;   /* 访问都在 ml_lock() 里，或在 ISR 内，无需 volatile */
/* 关中断执行（队列指针/统计字段被 ISR 共享） */
static uint32_t ml_lock(void)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    return primask;
}
static void ml_unlock(uint32_t primask)
{
    if (primask == 0u)
    {
        __enable_irq();
    }
}
/************************************************************************
 * 1. 接收：DMA 重启与中断入口
 ************************************************************************/
/* 循环 DMA 的寄存器级重启。
 *
 * 为什么不用 HAL_UART_Receive_DMA()：
 *   循环模式下 HAL 只在 UART_DMAReceiveCplt 里判断 (CCR & DMA_CCR_CIRC) == 0 才把
 *   RxState 复位成 READY（stm32f1xx_hal_uart.c 约 3047~3060 行），循环模式永远不复位，
 *   RxState 恒为 BUSY_RX；而 HAL_UART_Receive_DMA 在约 1447 行先判 RxState == READY，
 *   否则直接返回 HAL_BUSY —— 也就是说第一帧之后就再也武装不起来了。
 *
 * 为什么不用 HAL_UART_DMAStop()：
 *   它会把 hdmatx 一起 abort（约 1546~1557 行），IDLE 恰好落在发送一帧的中途时，
 *   那个命令会被截断在半路，电机收到残帧。
 *
 * 所以这里只碰 DMA1_Channel5 的 CCR/CNDTR 和标志位，不碰 HAL 的 UART 状态机。
 */
static void ml_rx_restart(void)
{
    __HAL_DMA_DISABLE(&hdma_usart1_rx);
    __HAL_DMA_CLEAR_FLAG(&hdma_usart1_rx, DMA_FLAG_GL5 | DMA_FLAG_TC5 | DMA_FLAG_HT5 | DMA_FLAG_TE5);
    hdma_usart1_rx.Instance->CNDTR = CMD_LEN;
    /* HAL 的错误分支会清掉 DMAR，只武装 DMA 通道不够 */
    SET_BIT(huart1.Instance->CR3, USART_CR3_DMAR);
    __HAL_DMA_ENABLE(&hdma_usart1_rx);
}
/* 中断上下文：把刚收到的一帧压进队列 */
static void ml_push_from_isr(const uint8_t *p, uint16_t len)
{
    ml_frame_t *slot;
    if (len > ML_FRAME_MAX)
    {
        s_stat.rx_bad_len++;
        return;
    }
    if (s_count >= ML_QUEUE_DEPTH)
    {
        /* 队列满：丢最旧的一帧，保住最新的（等应答时新的才有意义） */
        s_tail = (uint8_t)((s_tail + 1u) % ML_QUEUE_DEPTH);
        s_count--;
        s_stat.rx_overflow++;
    }
    slot = &s_queue[s_head];
    slot->len = len;
    slot->seq = ++s_seq;
    memcpy(slot->raw, (const void *)p, len);
    s_head = (uint8_t)((s_head + 1u) % ML_QUEUE_DEPTH);
    s_count++;
    s_stat.rx_frames++;
}
void ML_Init(void)
{
    uint32_t i;
    uint32_t primask;
    primask = ml_lock();
    for (i = 0u; i < ML_QUEUE_DEPTH; i++)
    {
        s_queue[i].len = 0u;
        s_queue[i].seq = 0u;
    }
    s_head = 0u;
    s_tail = 0u;
    s_count = 0u;
    s_seq = 0u;
    memset(&s_stat, 0, sizeof(s_stat));
    ml_unlock(primask);
    memset(s_tx, 0, sizeof(s_tx));
    rxFrameFlag = false;   /* 旧接口变量，同步维护，供以前的代码继续用 */
    rxCount = 0u;
    __HAL_UART_CLEAR_IDLEFLAG(&huart1);
    __HAL_UART_ENABLE_IT(&huart1, UART_IT_IDLE);
    /* 只在初始化时用一次 HAL 来启动循环 DMA；之后的重启都走 ml_rx_restart() */
    (void)HAL_UART_Receive_DMA(&huart1, (uint8_t *)rxCmd, CMD_LEN);
    /* 255 字节缓冲的 TC/HT 中断没有意义，关掉可以减少一次空中断 */
    __HAL_DMA_DISABLE_IT(&hdma_usart1_rx, DMA_IT_TC | DMA_IT_HT);
}
void ML_OnIdleFromISR(void)
{
    uint32_t remain;
    uint16_t len;
    __HAL_UART_CLEAR_IDLEFLAG(&huart1);      /* 读 SR 再读 DR，清 IDLE 标志 */
    __HAL_DMA_DISABLE(&hdma_usart1_rx);      /* 冻结 CNDTR，同时挡住后续字节 */
    remain = __HAL_DMA_GET_COUNTER(&hdma_usart1_rx);
    if (remain > (uint32_t)CMD_LEN)
    {
        remain = (uint32_t)CMD_LEN;          /* 防御：CNDTR 异常时不越界 */
    }
    len = (uint16_t)((uint32_t)CMD_LEN - remain);
    if (len == 0u)
    {
        s_stat.rx_idle_empty++;              /* 只有噪声/半个字节的 IDLE，忽略 */
    }
    else
    {
        ml_push_from_isr((const uint8_t *)rxCmd, len);
        rxCount = (uint8_t)len;              /* 旧接口变量 */
        rxFrameFlag = true;
    }
    ml_rx_restart();                         /* 必须在拷贝之后才重新武装 */
}
/************************************************************************
 * 2. 发送
 ************************************************************************/
bool Motor_Send(const volatile uint8_t *frame, uint16_t len)
{
    uint32_t t0;
    uint32_t i;
    HAL_StatusTypeDef st;
    if ((frame == NULL) || (len == 0u) || (len > ML_FRAME_MAX))
    {
        s_stat.tx_drop++;
        return false;
    }
    t0 = HAL_GetTick();
    /* 1) 先等上一帧的 DMA 真正结束。
     *    CCR.EN 由硬件在传输完成时清零，是 __IO 寄存器，轮询不怕编译器优化；
     *    huart1.gState 不是 volatile，裸轮询在 -O2 下可能被优化成死循环。
     *    顺序很关键：必须"先等到空"再 memcpy，否则等于边发边改，帧尾会乱。 */
    while ((hdma_usart1_tx.Instance->CCR & (uint32_t)DMA_CCR_EN) != 0u)
    {
        if ((uint32_t)(HAL_GetTick() - t0) > ML_TX_TIMEOUT_MS)
        {
            s_stat.tx_drop++;
            return false;
        }
    }
    /* 2) 拷进私有缓冲，调用方的 static cmd[] 立刻可以复用。
     *    逐字节拷而不是 memcpy：源可能是 volatile（__IO）缓冲，memcpy 需要强转掉
     *    volatile，等于告诉编译器"别管可见性"，不如老老实实一个一个读。 */
    for (i = 0u; i < len; i++)
    {
        s_tx[i] = frame[i];
    }
    /* 3) 发。DMA 结束时 TC 中断还没来得及把 gState 置回 READY 的几微秒里，
     *    HAL_UART_Transmit_DMA 会返回 HAL_BUSY，重试即可。 */
    /* 阻塞发送：13 字节 @115200 约 1.1 ms，一帧的开销可以忽略。
     * 现场对照结果：同样的帧用 HAL_UART_Transmit() 能驱动电机，
     * 用 HAL_UART_Transmit_DMA() 却完全没有反应（驱动器一帧都没收到），
     * 所以这里改成阻塞路径，把“帧到底发出去没有”变成确定的事。 */
    st = HAL_UART_Transmit(&huart1, s_tx, len, ML_TX_TIMEOUT_MS);
    if (st != HAL_OK)
    {
        s_stat.tx_drop++;
        return false;
    }

    s_stat.tx_frames++;
    return true;
}
/************************************************************************
 * 3. 接收队列
 ************************************************************************/
bool ML_TakeFrame(ml_frame_t *out)
{
    bool ok = false;
    uint32_t primask;
    if (out == NULL)
    {
        return false;
    }
    primask = ml_lock();
    if (s_count > 0u)
    {
        *out = s_queue[s_tail];
        s_tail = (uint8_t)((s_tail + 1u) % ML_QUEUE_DEPTH);
        s_count--;
        ok = true;
    }
    ml_unlock(primask);
    return ok;
}
void ML_Flush(void)
{
    uint32_t primask = ml_lock();
    s_tail = s_head;
    s_count = 0u;
    rxFrameFlag = false;
    ml_unlock(primask);
}
/************************************************************************
 * 4. 等待与校验
 ************************************************************************/
static ml_status_t ml_check(const ml_frame_t *f, uint8_t addr, uint8_t func, uint16_t exp_len)
{
    if ((f->len < 3u) || (f->len > ML_FRAME_MAX))
    {
        return ML_BAD_LEN;
    }
    if (f->raw[f->len - 1u] != 0x6Bu)
    {
        return ML_BAD_TAIL;
    }
    if ((addr != 0u) && (f->raw[0] != addr))
    {
        return ML_BAD_ADDR;
    }
    if (f->raw[1] != func)
    {
        return ML_BAD_FUNC;
    }
    if ((exp_len != 0u) && (f->len != exp_len))
    {
        return ML_BAD_LEN;
    }
    return ML_OK;
}
ml_status_t ML_WaitAck(uint8_t addr, uint8_t func, uint16_t exp_len,
                       ml_frame_t *out, uint32_t timeout_ms)
{
    uint32_t t0 = HAL_GetTick();
    ml_frame_t f;
    if (timeout_ms == 0u)
    {
        timeout_ms = ML_ACK_TIMEOUT_MS;
    }
    for (;;)
    {
        if (ML_TakeFrame(&f))
        {
            if (ml_check(&f, addr, func, exp_len) == ML_OK)
            {
                if (out != NULL)
                {
                    *out = f;
                }
                return ML_OK;
            }
            s_stat.rx_unmatched++;   /* 无关帧：可能是上一条命令迟到的应答 */
        }
        if ((uint32_t)(HAL_GetTick() - t0) >= timeout_ms)
        {
            break;
        }
    }
    s_stat.ack_timeout++;
    return ML_TIMEOUT;
}
/* 0x36「读取实时位置」应答：addr | 0x36 | 符号 | d3 d2 d1 d0 | 0x6B，共 8 字节 */
bool ML_GetPosDeg(const ml_frame_t *f, float *deg)
{
    uint32_t u;
    float    v;
    if ((f == NULL) || (deg == NULL))
    {
        return false;
    }
    if ((f->len != 8u) || (f->raw[1] != 0x36u) || (f->raw[7] != 0x6Bu))
    {
        return false;
    }
    u = ((uint32_t)f->raw[3] << 24) | ((uint32_t)f->raw[4] << 16) |
        ((uint32_t)f->raw[5] << 8)  |  (uint32_t)f->raw[6];
    v = (float)(int32_t)u;                 /* 先按位拼成整数，避免移位溢出 */
    v = v * (360.0f / ML_POS_CNT_PER_REV);
    if (f->raw[2] != 0u)
    {
        v = -v;                            /* 对 float 取负，不要对整数取负（-INT32_MIN 会溢出） */
    }
    *deg = v;
    return true;
}
bool ML_ReadPosDeg(uint8_t addr, float *deg, uint32_t timeout_ms)
{
    uint8_t    cmd[3];
    ml_frame_t f;
    cmd[0] = addr;
    cmd[1] = 0x36u;                        /* 读取实时位置 */
    cmd[2] = 0x6Bu;                        /* 校验字节 */
    ML_Flush();                            /* 丢弃上一条命令迟到的应答，避免张冠李戴 */
    if (!Motor_Send(cmd, 3u))
    {
        return false;
    }
    if (ML_WaitAck(addr, 0x36u, 8u, &f, timeout_ms) != ML_OK)
    {
        return false;
    }
    return ML_GetPosDeg(&f, deg);
}
/* 位置模式「到达目标」通知有两种帧形，都必须认：
 *   FD 9F 6B          手册形式，3 字节，不带地址
 *   addr FD 9F 6B     带地址前缀，4 字节
 * 注意 0xFD 后面跟 status 也是命令应答，两者只能靠第 3 字节是不是 0x9F 区分。 */
static bool ml_is_target_frame(const ml_frame_t *f, uint8_t addr)
{
    if ((f->len == 3u) && (f->raw[0] == 0xFDu) && (f->raw[1] == 0x9Fu) && (f->raw[2] == 0x6Bu))
    {
        return true;
    }
    if ((f->len == 4u) && (f->raw[1] == 0xFDu) && (f->raw[2] == 0x9Fu) && (f->raw[3] == 0x6Bu) &&
        ((addr == 0u) || (f->raw[0] == addr)))
    {
        return true;
    }
    return false;
}
bool ML_IsAtTarget(uint8_t addr, uint32_t timeout_ms)
{
    uint32_t   t0 = HAL_GetTick();
    ml_frame_t f;
    if (timeout_ms == 0u)
    {
        timeout_ms = ML_ACK_TIMEOUT_MS;
    }
    for (;;)
    {
        if (ML_TakeFrame(&f))
        {
            if (ml_is_target_frame(&f, addr))
            {
                return true;
            }
        }
        if ((uint32_t)(HAL_GetTick() - t0) >= timeout_ms)
        {
            return false;
        }
    }
}
ml_stats_t ML_Stats(void)
{
    ml_stats_t s;
    uint32_t   primask = ml_lock();
    s = s_stat;                            /* 关中断取快照，避免读到半更新的字段 */
    ml_unlock(primask);
    return s;
}
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART3) PiLink_OnUartError();
    if (huart->Instance != USART1) {
        return;
    }
    s_stat.rx_error++;                      /* 新增统计字段 */
    /* 循环 DMA 下 HAL_UART_Receive_DMA() 只在 RxState==READY 时才真正重启，
     * 首次启动之后 RxState 一直是 BUSY_RX，所以错误回调里再调它只会拿到
     * HAL_BUSY —— 位置帧收错一次（噪声/波特率抖动/插拔）就永久收不到应答。
     * 这里绕开 HAL：读 SR/DR 清 ORE/FE/NE，再把 RxState 复位，最后按
     * ml_rx_restart() 自己把 DMA 与 DMAR 重新装好。 */
    (void)huart1.Instance->SR;
    (void)huart1.Instance->DR;
    if (huart1.RxState != HAL_UART_STATE_READY)
    {
        huart1.RxState = HAL_UART_STATE_READY;
    }
    ml_rx_restart();
}