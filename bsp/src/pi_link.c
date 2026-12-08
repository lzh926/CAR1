//
// Created by liangzihao on 2026/12/4.
//
/**
  ******************************************************************************
  * @file    pi_link.c
  * @brief   树莓派链路层实现（USART3）
  *
  * 数据流：
  *   树莓派 --USART3 RX--> 接收中断 PiLink_OnRxFromISR() --> 环形缓冲 s_rx[]
  *        --> 主循环 PiLink_Poll() 取字节 --> pi_feed() 找帧/校验/分发
  *        --> PiLink_AppHandleCommand()
  *   动作结束 --> PiLink_ReplyResult() --> s_txq[] --> PiLink_Poll() 里
  *        HAL_UART_Transmit_IT() --> 发送完成中断只清 s_tx_busy
  ******************************************************************************
  */
#include "main.h"
#include "usart.h"

#include <string.h>

#include "../../bsp/inc/pi_link.h"

/* ============================== 内部变量 ============================== */
static pi_link_stats_t s_stat;

/* 接收：中断写 head，主循环写 tail，单生产者/单消费者，无需临界区 */
static volatile uint8_t  s_rx[PI_LINK_RX_BUF_SIZE];
static volatile uint16_t s_rx_head;
static volatile uint16_t s_rx_tail;
static uint8_t           s_rx_byte;          /* HAL 逐字节接收的落点 */

/* 组帧用直线缓冲（只主循环访问） */
static uint8_t  s_lin[PI_LINK_FRAME_MAX];
static uint16_t s_lin_len;

/* 发送队列 */
typedef struct
{
    uint8_t len;
    uint8_t buf[PI_LINK_FRAME_MAX];
} pi_tx_frame_t;
typedef enum
{
    PI_TX_NORMAL = 0,      /* 心跳 / TRACE：周期性，队列紧张时可丢 */
    PI_TX_URGENT = 1       /* RESULT：上位机在等，任何情况都不许丢 */
} pi_tx_prio_t;

static pi_tx_frame_t s_txq[PI_LINK_TXQ_DEPTH];
static uint16_t      s_tx_head;
static uint16_t      s_tx_tail;

static uint8_t          s_tx_buf[PI_LINK_FRAME_MAX];
static volatile uint8_t s_tx_busy;

/* 协议状态 */
static uint8_t  s_seq;             /* 发送序号，每帧自增 */
static uint8_t  s_inflight_seq;    /* 在途命令的 SEQ */
static bool     s_inflight;        /* 是否有命令在执行（已收下、未回 RESULT） */

/* 调度时间戳 */
static uint32_t s_next_hb;
static uint32_t s_next_trace;

static const uint8_t s_code_ok   = 0u;
static const uint8_t s_code_fail = 1u;

static uint32_t s_inflight_tick;      /* P1-6：在途起始时刻 */
static bool     s_reply_pending;      /* P1-5：RESULT 已在等待重发 */
static uint8_t  s_reply_code;         /* P1-5：待发的结果码 */
static uint8_t  s_tx_retry;
/* 发送（扩充） */
static uint32_t s_tx_start_tick;      /* P1-9：本次发送起始时刻 */
/* ============================== CRC8 ============================== */
/* poly 0x07, init 0x00, 不反射, xorout 0x00 —— 与 PROTOCOL.md 一致。
 * 帧长最多 52 字节，用逐位算法即可，省掉 256 字节查表。 */
static uint8_t pi_crc8(const uint8_t *data, uint16_t len)
{
    uint8_t crc = 0u;
    uint16_t i;
    uint8_t  bit;

    for (i = 0u; i < len; i++)
    {
        crc ^= data[i];
        for (bit = 0u; bit < 8u; bit++)
        {
            if (crc & 0x80u)
            {
                crc = (uint8_t)((crc << 1) ^ 0x07u);
            }
            else
            {
                crc = (uint8_t)(crc << 1);
            }
        }
    }
    return crc;
}

/* ============================== 发送队列 ============================== */

static bool pi_enqueue_seq(uint8_t seq, uint8_t object, uint8_t type,
                           const uint8_t *payload, uint8_t len,
                           pi_tx_prio_t prio)
{
    uint16_t       used;
    uint16_t       cap;
    pi_tx_frame_t *f;

    if (len > PI_LINK_MAX_PAYLOAD)
    {
        return false;
    }

    /* 已占用槽位数：head 不追 tail，所以可存容量是 DEPTH-1 */
    used = (uint16_t)((s_tx_head + PI_LINK_TXQ_DEPTH - s_tx_tail) % PI_LINK_TXQ_DEPTH);

    /* 背景帧只能用“总容量 - 预留”，给 RESULT 留出 PI_LINK_TXQ_RESERVED 个槽 */
    cap = (prio == PI_TX_URGENT) ? (PI_LINK_TXQ_DEPTH - 1u)
                                 : (PI_LINK_TXQ_DEPTH - 1u - PI_LINK_TXQ_RESERVED);

    if (used >= cap)
    {
        s_stat.tx_drop++;
        return false;
    }

    f = &s_txq[s_tx_head];
    f->len    = (uint8_t)(7u + len);
    f->buf[0] = PI_LINK_HDR0;
    f->buf[1] = PI_LINK_HDR1;
    f->buf[2] = seq;
    f->buf[3] = object;
    f->buf[4] = type;
    f->buf[5] = len;
    if ((payload != NULL) && (len > 0u))
    {
        memcpy(&f->buf[6], payload, len);
    }
    f->buf[6u + len] = pi_crc8(&f->buf[2], (uint16_t)(4u + len));

    s_tx_head = (uint16_t)((s_tx_head + 1u) % PI_LINK_TXQ_DEPTH);
    return true;
}

static bool pi_enqueue(uint8_t object, uint8_t type,
                       const uint8_t *payload, uint8_t len,
                       pi_tx_prio_t prio)
{
    uint8_t seq = s_seq++;
    return pi_enqueue_seq(seq, object, type, payload, len, prio);
}

static void pi_tx_kick(void)
{
    pi_tx_frame_t    *f;
    HAL_StatusTypeDef st;

    if ((s_tx_busy != 0u) || (s_tx_tail == s_tx_head))
    {
        return;
    }

    f = &s_txq[s_tx_tail];
    memcpy(s_tx_buf, f->buf, f->len);

    s_tx_busy       = 1u;                 /* 先置忙再启动，见 P1-9 */
    s_tx_start_tick = HAL_GetTick();

    st = HAL_UART_Transmit_IT(&huart3, s_tx_buf, f->len);
    if (st == HAL_OK)
    {
        s_tx_tail = (uint16_t)((s_tx_tail + 1u) % PI_LINK_TXQ_DEPTH);   /* 成功才出队 */
        s_stat.tx_frames++;
        s_tx_retry = 0u;
        return;
    }

    s_tx_busy = 0u;

    if (st == HAL_BUSY)
    {
        if (++s_tx_retry < PI_LINK_TX_RETRY_MAX)
        {
            s_stat.tx_retry++;            /* 下轮 Poll 再试，不丢帧 */
            return;
        }
        /* 连续多次 BUSY：gState 已异常，强制回收，避免永久卡死 */
        s_stat.tx_stuck++;
        (void)HAL_UART_AbortTransmit(&huart3);   /* 关 TXEIE/TCIE，gState 回 READY */
        s_tx_retry = 0u;
    }

    s_stat.tx_drop++;
    s_tx_tail = (uint16_t)((s_tx_tail + 1u) % PI_LINK_TXQ_DEPTH);       /* 其它错误：丢帧防死锁 */
}

/* ============================== 收帧 ============================== */
/* 需要的 LEN，未知对象/类型返回 -1 */
static int8_t pi_expected_len(uint8_t object, uint8_t type)
{
    switch (object)
    {
    case PI_OBJ_WHEEL:
        if (type == PI_WHEEL_MOVE)   { return 3; }
        if (type == PI_WHEEL_ROTATE) { return 2; }
        break;

    case PI_OBJ_ROD:
        if (type == PI_ROD_MOVE)     { return 1; }
        break;

    case PI_OBJ_JAW:
        if (type == PI_JAW_SWITCH)   { return 1; }
        break;

    case PI_OBJ_ROTATION:
        if (type == PI_ROTATION_ROTATE) { return 1; }
        break;

    default:
        break;                          /* 含 R_PI：树莓派不该发这两个对象给 STM32 */
    }
    return -1;
}

static void pi_dispatch(const uint8_t *frame, uint8_t payload_len)
{
    /* frame 指向 SEQ，即 frame[0]=SEQ, [1]=OBJECT, [2]=TYPE, [3]=LEN, [4..]=PAYLOAD */
    uint8_t        seq = frame[0];
    uint8_t        object = frame[1];
    uint8_t        type = frame[2];
    const uint8_t *payload = &frame[4];
    int8_t         exp = pi_expected_len(object, type);

    if ((exp < 0) || ((uint8_t)exp != payload_len))
    {
        s_stat.rx_bad_obj++;
        (void)pi_enqueue_seq(seq, PI_OBJ_RPI, PI_RPI_RESULT, &s_code_fail, 1u, PI_TX_URGENT);
        return;
    }

    if (s_inflight)
    {
        /* PROTOCOL v1.0：一次只允许一条命令在途。旧动作不动，新命令直接拒绝。 */
        s_stat.rx_busy++;
        (void)pi_enqueue_seq(seq, PI_OBJ_RPI, PI_RPI_RESULT, &s_code_fail, 1u, PI_TX_URGENT);
        return;
    }
    s_inflight_seq  = seq;
    s_inflight      = true;
    s_inflight_tick = HAL_GetTick();

    {
        pi_link_cmd_result_t res = PiLink_AppHandleCommand(object, type, payload, payload_len);

        if (!s_inflight)
        {
            return;
        }

        if (res == PI_CMD_REJECT)
        {
            (void)pi_enqueue_seq(seq, PI_OBJ_RPI, PI_RPI_RESULT, &s_code_fail, 1u, true);
            s_inflight = false;
            return;
        }
        if (res == PI_CMD_DONE)
        {
            (void)pi_enqueue_seq(seq, PI_OBJ_RPI, PI_RPI_RESULT, &s_code_ok, 1u, true);
            s_inflight = false;
            return;
        }
    }

    /* 已收下，动作由应用层异步执行，结束时调 PiLink_ReplyResult() */
    s_inflight_seq = seq;
    s_inflight = true;
}

static void pi_lin_shift(void)
{
    if (s_lin_len > 0u)
    {
        memmove(s_lin, &s_lin[1], (size_t)(s_lin_len - 1u));
        s_lin_len--;
    }
}

/**
  * @brief 往组帧缓冲喂 1 字节，凑齐一帧就分发。
  * @note  CRC 错时只丢 1 字节重扫，而不是丢整帧：LEN 字段本身也可能被干扰，
  *        丢整帧容易把后面真正的一帧一起吞掉。
  */
static void pi_feed(uint8_t byte)
{
    if (s_lin_len >= PI_LINK_FRAME_MAX)
    {
        s_stat.rx_drop++;                /* 理论上到不了：解析总能在缓冲满之前出结果 */
        pi_lin_shift();
    }
    s_lin[s_lin_len++] = byte;

    for (;;)
    {
        uint8_t  plen;
        uint16_t total;

        if (s_lin_len < 2u)
        {
            return;
        }
        if ((s_lin[0] != PI_LINK_HDR0) || (s_lin[1] != PI_LINK_HDR1))
        {
            pi_lin_shift();
            continue;
        }
        if (s_lin_len < 6u)              /* 还没收到 LEN 字段 */
        {
            return;
        }

        plen = s_lin[5];
        if (plen > PI_LINK_MAX_PAYLOAD)
        {
            s_stat.rx_bad_len++;
            pi_lin_shift();
            continue;
        }

        total = (uint16_t)(7u + plen);
        if (s_lin_len < total)
        {
            return;
        }

        if (pi_crc8(&s_lin[2], (uint16_t)(4u + plen)) != s_lin[6u + plen])
        {
            s_stat.rx_bad_crc++;
            pi_lin_shift();
            continue;
        }

        s_stat.rx_frames++;
        pi_dispatch(&s_lin[2], plen);
        s_lin_len = 0u;
        return;
    }
}

/* ============================== 周期发送 ============================== */
static void pi_send_heartbeats(void)
{
    static const uint8_t objects[5] = {
        PI_OBJ_WHEEL, PI_OBJ_ROD, PI_OBJ_JAW, PI_OBJ_ROTATION, PI_OBJ_RPI
    };
    uint8_t i;

    for (i = 0u; i < 5u; i++)
    {
        uint8_t state = PiLink_AppHeartbeatState(objects[i]);
        (void)pi_enqueue(objects[i], PI_TYPE_HEART, &state, 1u, PI_TX_NORMAL);
    }
}

static void pi_send_trace(void)
{
    uint8_t bits = 0u;

    if (!PiLink_AppGetTraceBits(&bits))
    {
        bits = 0u;                       /* 没有循迹数据时按“全白”上报，见 README */
    }
    (void)pi_enqueue(PI_OBJ_RPI, PI_RPI_TRACE, &bits, 1u, PI_TX_NORMAL);
}

/* ============================== 对外接口 ============================== */
void PiLink_Init(void)
{
    memset(&s_stat, 0, sizeof(s_stat));

    s_rx_head = 0u;
    s_rx_tail = 0u;
    s_tx_head = 0u;
    s_tx_tail = 0u;
    s_tx_busy = 0u;
    s_lin_len = 0u;

    s_seq = 0u;
    s_inflight = false;
    s_inflight_seq = 0u;

    s_next_hb = HAL_GetTick() + PI_LINK_HB_PERIOD_MS;
    s_next_trace = HAL_GetTick() + PI_LINK_TRACE_PERIOD_MS;

    (void)HAL_UART_Receive_IT(&huart3, &s_rx_byte, 1u);
}

void PiLink_Poll(void)
{
    if ((s_tx_busy != 0u) &&
    ((uint32_t)(HAL_GetTick() - s_tx_start_tick) >= PI_LINK_TX_TIMEOUT_MS))
    {
        s_stat.tx_stuck++;
        (void)HAL_UART_AbortTransmit(&huart3);
        s_tx_busy = 0u;
        s_stat.tx_drop++;            /* 被卡住的那一帧算丢弃（上位机靠超时/CRC 兜底） */
    }

    /* 0. 应用层毫秒级节拍：速度模式靠时间停车，不能等 100ms 的 TRACE */
    PiLink_AppPoll();

    uint32_t now = HAL_GetTick();

    /* 1. 把环形缓冲里的字节喂给组帧器 */
    while (s_rx_tail != s_rx_head)
    {
        uint8_t byte = s_rx[s_rx_tail];
        s_rx_tail = (uint16_t)((s_rx_tail + 1u) % PI_LINK_RX_BUF_SIZE);
        pi_feed(byte);
    }

    /* 2. 心跳 500ms（一次发 5 帧） */
    if ((int32_t)(now - s_next_hb) >= 0)
    {
        pi_send_heartbeats();
        s_next_hb += PI_LINK_HB_PERIOD_MS;
        if ((int32_t)(now - s_next_hb) >= 0)   /* 落后超过一个周期：别追帧，重新对齐 */
        {
            s_next_hb = now + PI_LINK_HB_PERIOD_MS;
        }
    }

    /* 3. TRACE：周期由 PI_LINK_TRACE_PERIOD_MS 决定（当前 10 ms / 100 Hz） */
    if ((int32_t)(now - s_next_trace) >= 0)
    {
        pi_send_trace();
        s_next_trace += PI_LINK_TRACE_PERIOD_MS;
        if ((int32_t)(now - s_next_trace) >= 0)
        {
            s_next_trace = now + PI_LINK_TRACE_PERIOD_MS;
        }
    }
    if (s_reply_pending)
    {
        if (pi_enqueue_seq(s_inflight_seq, PI_OBJ_RPI, PI_RPI_RESULT, &s_reply_code, 1u,PI_TX_URGENT))
        {
            s_reply_pending = false;
            s_inflight      = false;
        }
    }
    /* 4. 启动下一帧发送 */
    pi_tx_kick();
}

bool PiLink_ReplyResult(uint8_t code)
{
    if (!s_inflight)
    {
        return false;
    }
    if (s_reply_pending)                  /* 上一份结果还没发出去，忽略重复调用 */
    {
        return true;
    }

    if (pi_enqueue_seq(s_inflight_seq, PI_OBJ_RPI, PI_RPI_RESULT, &code, 1u, PI_TX_URGENT))
    {
        s_inflight = false;
        return true;
    }

    /* 队列连预留槽都满了：结果由模块接管，Poll 里重试，链路暂不释放 */
    s_reply_code    = code;
    s_reply_pending = true;

    return PiLink_ReplyResultFor(s_inflight_seq, code);/* 返回 true 表示“已接管”，语义需在头文件注明 */
}

bool PiLink_IsBusy(void)
{
    return s_inflight;
}

pi_link_stats_t PiLink_Stats(void)
{
    return s_stat;
}

/* ============================== 中断入口 ============================== */
void PiLink_OnRxFromISR(uint8_t byte)
{
    uint16_t next = (uint16_t)((s_rx_head + 1u) % PI_LINK_RX_BUF_SIZE);

    if (next == s_rx_tail)
    {
        s_stat.rx_drop++;                /* 主循环来不及取：丢新字节，保留旧数据 */
        return;
    }
    s_rx[s_rx_head] = byte;
    s_rx_head = next;
}

void PiLink_OnTxDoneFromISR(void)
{
    s_tx_busy = 0u;
}

void PiLink_OnUartError(void)
{
    s_stat.uart_err++;
    /* HAL 在错误回调前已经终止接收，这里重新挂上；HAL_BUSY 说明还在收，忽略 */
    (void)HAL_UART_Receive_IT(&huart3, &s_rx_byte, 1u);
}

/* ============================== HAL 回调 ============================== */
#if (PI_LINK_OWNS_UART_CALLBACKS != 0)
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance != USART3)
    {
        return;
    }
    PiLink_OnRxFromISR(s_rx_byte);
    (void)HAL_UART_Receive_IT(&huart3, &s_rx_byte, 1u);
}

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
    /* 注意：USART1 的 DMA 发送结束也会进这个回调，必须按 Instance 区分 */
    if (huart->Instance == USART3)
    {
        PiLink_OnTxDoneFromISR();
    }
}
#endif

/* ========================= 应用层钩子的默认实现（弱符号） ========================= */
/* 你只要在自己工程里定义同名函数就能覆盖，不用改本文件。                        */

PI_LINK_APP_HOOK pi_link_cmd_result_t PiLink_AppHandleCommand(uint8_t object, uint8_t type,
                                                              const uint8_t *payload, uint8_t len)
{
    (void)object; (void)type; (void)payload; (void)len;
    return PI_CMD_REJECT;      /* 什么都没接：一律回 RESULT(1)，让主机知道命令没被执行 */
}

PI_LINK_APP_HOOK uint8_t PiLink_AppHeartbeatState(uint8_t object)
{
    (void)object;
    return 0u;                 /* 报“正常”，避免上位机一上来就报故障 */
}

PI_LINK_APP_HOOK bool PiLink_AppGetTraceBits(uint8_t *bits)
{
    (void)bits;
    return false;              /* 没有循迹数据：TRACE 帧发 0 */
}

PI_LINK_APP_HOOK void PiLink_AppOnTraceByte(uint8_t byte)
{
    (void)byte;
}

PI_LINK_APP_HOOK void PiLink_AppPoll(void)
{
    /* 默认什么都不做；应用层覆盖后可拿到毫秒级节拍 */
}
//以下是看门狗
void PiLink_KeepAlive(void)
{
    if (s_inflight)
    {
        s_inflight_tick = HAL_GetTick();
    }
}

uint8_t PiLink_InflightSeq(void)
{
    return s_inflight_seq;
}

bool PiLink_ReplyResultFor(uint8_t seq, uint8_t code)
{
    if ((!s_inflight) || (seq != s_inflight_seq))
    {
        return false;          /* 迟到的回复：这条命令已经被超时/抢占处理过 */
    }
    if (!s_inflight)
    {
        return false;
    }
    if (s_reply_pending)                  /* 上一份结果还没发出去，忽略重复调用 */
    {
        return true;
    }

    if (pi_enqueue_seq(s_inflight_seq, PI_OBJ_RPI, PI_RPI_RESULT, &code, 1u, true))
    {
        s_inflight = false;
        return true;
    }

    /* 队列连预留槽都满了：结果由模块接管，Poll 里重试，链路暂不释放 */
    s_reply_code    = code;
    s_reply_pending = true;
    return true;                          /* 返回 true 表示“已接管”，语义需在头文件注明 */
}

