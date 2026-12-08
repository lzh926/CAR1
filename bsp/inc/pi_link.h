//
// Created by liangzihao on 2026/12/4.
//

/**
  ******************************************************************************
  * @file    pi_link.h
  * @brief   树莓派链路层：USART3 帧收发 + 协议校验 + 心跳/TRACE 调度
  *
  * 帧格式（PROTOCOL.md v1.0）：
  *   AA 55 | SEQ | OBJECT | TYPE | LEN | PAYLOAD(LEN) | CRC8
  *   CRC8：多项式 0x07，初值 0，不反射，结果不异或；范围 SEQ..PAYLOAD 共 4+LEN 字节。
  *
  * 设计约束：
  *   1. USART3 用“逐字节接收中断 + 环形缓冲”，中断里只把字节塞进环形缓冲；
  *      拆帧、CRC、分发全部在主循环 PiLink_Poll() 里做，避免中断里跑长逻辑。
  *   2. 发送走队列：主循环里用 HAL_UART_Transmit_IT() 一帧一帧发，
  *      发送完成中断里只清 busy 标志。
  *   3. 所有对外发送都带 SEQ（每帧自增），心跳/TRACE 也占 SEQ。
  *
  * 本文件只负责“通信”：收帧、校验、分发回调、发 RESULT/心跳/TRACE。
  * 不含任何电机、运动学、动作执行代码——那些由你在 PiLink_App* 钩子里自己实现
  * （见本文件末尾的“应用层钩子”，默认是空实现）。
  ******************************************************************************
  */
#ifndef PI_LINK_H
#define PI_LINK_H

#include <stdint.h>
#include <stdbool.h>
#define PI_LINK_TX_RETRY_MAX  3u
/* ------------------------------ 协议常量 ------------------------------ */
#define PI_LINK_HDR0            0xAAu
#define PI_LINK_HDR1            0x55u
#define PI_LINK_MAX_PAYLOAD     48u
#define PI_LINK_FRAME_MAX       (7u + PI_LINK_MAX_PAYLOAD)   /* 55 字节 */

#define PI_OBJ_WHEEL            0x01u
#define PI_OBJ_ROD              0x02u
#define PI_OBJ_JAW              0x03u
#define PI_OBJ_ROTATION         0x04u
#define PI_OBJ_RPI              0x05u

#define PI_TYPE_HEART           0x0Fu

#define PI_WHEEL_MOVE           0x01u
#define PI_WHEEL_ROTATE         0x02u
#define PI_ROD_MOVE             0x01u
#define PI_JAW_SWITCH           0x01u
#define PI_ROTATION_ROTATE      0x01u

#define PI_RPI_RESULT           0x01u
#define PI_RPI_TRACE            0x02u

/* ------------------------------ 缓冲配置 ------------------------------ */
#ifndef PI_LINK_RX_BUF_SIZE
#define PI_LINK_RX_BUF_SIZE     256u    /* 字节环形缓冲，2 的幂最好，但非必须 */
#endif
#ifndef PI_LINK_TXQ_DEPTH
#define PI_LINK_TXQ_DEPTH       16u     /* 待发帧队列深度（心跳突发 5 帧 + TRACE + RESULT） */
#endif
#ifndef PI_LINK_HB_PERIOD_MS
#define PI_LINK_HB_PERIOD_MS    500u    /* 心跳周期 */
#endif
#ifndef PI_LINK_TRACE_PERIOD_MS
#define PI_LINK_TRACE_PERIOD_MS 10u     /* TRACE 周期：10 ms（100 Hz） */
#endif
#ifndef PI_LINK_TX_TIMEOUT_MS
#define PI_LINK_TX_TIMEOUT_MS  20u
#endif
#ifndef PI_LINK_TXQ_RESERVED
#define PI_LINK_TXQ_RESERVED    2u      /* 为 RESULT 预留的槽位，背景帧不得占用 */
#endif

#if (PI_LINK_TXQ_RESERVED >= (PI_LINK_TXQ_DEPTH - 1u))
#error "PI_LINK_TXQ_RESERVED must be less than PI_LINK_TXQ_DEPTH - 1"
#endif
/**
  * @brief 是否由本模块定义 HAL 的串口回调。
  *        - 默认 1：本工程里没有别人定义 HAL_UART_RxCpltCallback/TxCpltCallback；
  *        - 如果以后合入了别的串口驱动（例如 CAR_fix2 的 line_sensor.c 定义了
  *          HAL_UART_RxCpltCallback），把它改成 0，并在对方的回调里补一句
  *          PiLink_OnRxFromISR(byte)，否则会重复定义链接报错。
  */
#ifndef PI_LINK_OWNS_UART_CALLBACKS
#define PI_LINK_OWNS_UART_CALLBACKS 1
#endif
#ifndef PI_LINK_CMD_TIMEOUT_MS
#define PI_LINK_CMD_TIMEOUT_MS  10000u   /* 0 = 关闭在途超时 */
#endif

/** @brief 长动作执行中调用，刷新在途看门狗。 */
void PiLink_KeepAlive(void);

/** @brief 当前在途命令的 SEQ（无在途时返回值无意义）。 */
uint8_t PiLink_InflightSeq(void);

/** @brief 按 SEQ 回复，SEQ 不匹配（已超时/已被抢占）时丢弃并返回 false。 */
bool PiLink_ReplyResultFor(uint8_t seq, uint8_t code);
/* ------------------------------ 统计信息 ------------------------------ */
typedef struct
{
    volatile uint32_t rx_frames;     /* 收到并校验通过的帧 */
    volatile uint32_t rx_bad_crc;    /* CRC 错（丢 1 字节重扫） */
    volatile uint32_t rx_bad_len;    /* LEN > 48 */
    volatile uint32_t rx_bad_obj;    /* 未知对象/类型，或 LEN 与该消息不符 */
    volatile uint32_t rx_busy;       /* 上一条命令未完成时又收到命令 */
    volatile uint32_t rx_drop;       /* 环形缓冲溢出丢字节 */
    volatile uint32_t tx_frames;     /* 成功交给 HAL 的帧 */
    volatile uint32_t tx_drop;       /* 队列满 / HAL 忙导致丢帧 */
    volatile uint32_t uart_err;      /* USART3 溢出/帧错等 */
    volatile uint32_t tx_retry;    /* HAL_BUSY 重试次数 */
    volatile uint32_t tx_stuck;    /* 发送看门狗触发次数 */
    volatile uint32_t cmd_timeout; /* 在途命令超时次数 */
    volatile uint32_t rx_resync;   /* 组帧窗口整体作废次数 *//* USART3 溢出/帧错等 */
} pi_link_stats_t;

/* ------------------------------ 接口函数 ------------------------------ */

/** @brief 初始化 USART3 接收（MX_USART3_UART_Init 之后调用一次）。 */
void PiLink_Init(void);

/** @brief 主循环调用：拆帧、分发、心跳/TRACE 调度、启动发送。 */
void PiLink_Poll(void);

/**
  * @brief 动作执行完毕，回复“最近一条在途命令”的 RESULT。
  * @param code 0 成功，1 失败
  * @retval true 确实有在途命令并已入队；false 当前没有在途命令（调用者逻辑有误）
  * @note  只能在主循环上下文调用。
  */
bool PiLink_ReplyResult(uint8_t code);

/** @brief 当前是否有命令正在执行（已收下、还没回 RESULT）。 */
bool PiLink_IsBusy(void);

/** @brief 取统计快照。 */
pi_link_stats_t PiLink_Stats(void);

/* ------------------------------ 应用层钩子 ------------------------------ */

/**
  * @brief 应用层处理一条已通过帧层校验的命令时，返回的处理结果。
  *        - REJECT：立即回 RESULT(1)，不占用“在途”状态；
  *        - ACCEPT：本条命令进入“在途”，PiLink 不再收新命令；动作完成后由你的代码
  *                  调 PiLink_ReplyResult(0/1) 结束它在途；
  *        - DONE  ：瞬间完成，立即回 RESULT(0)，不占用在途。
  */
typedef enum
{
    PI_CMD_REJECT = 0,
    PI_CMD_ACCEPT = 1,
    PI_CMD_DONE   = 2
} pi_link_cmd_result_t;

/**
  * @brief 弱符号：本模块提供空实现，你在自己的 .c 里定义同名函数即可覆盖。
  *        注意签名必须完全一致，且不要加 static。
  */
#define PI_LINK_APP_HOOK __attribute__((weak))

/** @brief 收到一条合法命令（帧层已校验：对象/类型/LEN 都对）。 */
pi_link_cmd_result_t PiLink_AppHandleCommand(uint8_t object, uint8_t type,
                                             const uint8_t *payload, uint8_t len);

/** @brief 心跳里该对象的状态：0 正常，1 故障/未配置。默认全 0。 */
uint8_t PiLink_AppHeartbeatState(uint8_t object);

/** @brief 取当前 8 位循迹状态（bit0 最左 .. bit7 最右，1=压黑线）。默认无数据。 */
bool PiLink_AppGetTraceBits(uint8_t *bits);

/** @brief 循迹模块串口来 1 字节（如果循迹挂了另一路串口，把字节转到这来）。默认丢弃。 */
void PiLink_AppOnTraceByte(uint8_t byte);

/**
  * @brief 主循环节拍：PiLink_Poll() 每轮都会调一次（最快 1ms 一次）。
  *        给“到点必须立刻做”的事用，例如速度模式下按时停车。默认空实现，
  *        实现时不要加 static，并且要快（每轮都跑）。
  */
void PiLink_AppPoll(void);

/* ------------------------------ 中断入口 ------------------------------ */

/** @brief 收到 1 字节（在 USART3 接收完成中断里调用）。 */
void PiLink_OnRxFromISR(uint8_t byte);

/** @brief USART3 发送完成（在 HAL_UART_TxCpltCallback 里调用）。 */
void PiLink_OnTxDoneFromISR(void);

/** @brief USART3 出错（溢出/帧错等），重新挂接收。 */
void PiLink_OnUartError(void);

#endif /* PI_LINK_H */
