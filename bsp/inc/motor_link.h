//
// Created by liangzihao on 2026/12/2.
//

// 电机链路层 —— USART1 + DMA(循环) + IDLE 中断 的帧收发
//
// 这一层只干三件事，业务层（app/）不要绕过它直接碰 huart1：
//   1. 接收：IDLE 中断里把循环 DMA 收来的字节拷成一帧，压进队列
//   2. 发送：Motor_Send() 串行化，保证一帧一定完整走出 TX，不丢帧、不截断
//   3. 等待：ML_WaitAck() 阻塞等指定应答，带超时与统计
//
// 线程约定：
//   ML_OnIdleFromISR()        只能在 USART1 中断里调用
//   其余 ML_* / Motor_Send()  只能在 main 上下文调用（不要在中断里等应答）
//
#ifndef CAR_MOTOR_LINK_H
#define CAR_MOTOR_LINK_H
#include <stdbool.h>
#include <stdint.h>
#include "usart.h"
/* ---------------- 可调参数 ---------------- */
#define ML_FRAME_MAX        64u     /* 单帧最大字节数（ZDT 最长应答 57 字节） */
#define ML_QUEUE_DEPTH      8u      /* 接收队列深度，溢满时丢最旧的一帧 */
#define ML_TX_TIMEOUT_MS    10u     /* 等上一帧发完的最长时间（8 字节 @115200 约 0.7ms） */
#define ML_ACK_TIMEOUT_MS   30u     /* 默认应答超时 */
#define ML_POS_CNT_PER_REV  65536.0f /* 编码器单圈计数（16 位反馈） */
/* ---------------- 一帧原始数据 ---------------- */
typedef struct
{
    uint8_t  raw[ML_FRAME_MAX]; /* 原始字节，raw[0] 为地址，最后一字节为 0x6B */
    uint16_t len;               /* 有效字节数 */
    uint32_t seq;               /* 递增序号，用来判断"是不是新的一帧" */
} ml_frame_t;
/* ---------------- 校验结果 ---------------- */
typedef enum
{
    ML_OK = 0,      /* 帧合法且匹配 */
    ML_TIMEOUT,     /* 等不到应答 */
    ML_BAD_LEN,     /* 长度不对 */
    ML_BAD_TAIL,    /* 帧尾不是 0x6B */
    ML_BAD_ADDR,    /* 地址不匹配 */
    ML_BAD_FUNC,    /* 功能码不匹配 */
    ML_BAD_DATA,    /* 数据段解析失败 */
} ml_status_t;
/* ---------------- 统计（排查通信问题先看这个） ---------------- */
typedef struct
{
    uint32_t rx_error;      /*错误计数*/
    uint32_t rx_frames;     /* 收到的有效帧数 */
    uint32_t rx_idle_empty; /* 空 IDLE（噪声/半个字节） */
    uint32_t rx_overflow;   /* 队列溢出，丢掉的旧帧数 */
    uint32_t rx_bad_len;    /* 超长帧（> ML_FRAME_MAX） */
    uint32_t rx_unmatched;  /* 等应答时被跳过的无关帧 */
    uint32_t tx_frames;     /* 成功发出的帧数 */
    uint32_t tx_retry;      /* 因 HAL_BUSY 重试的次数（正常也很少） */
    uint32_t tx_drop;       /* 超时/长度非法，丢掉没发出去的帧数 */
    uint32_t ack_timeout;   /* 应答超时次数 */
} ml_stats_t;
/* ---------------- 初始化与中断入口 ---------------- */
void ML_Init(void);            /* main() 里 MX_USART1_UART_Init() 之后调用一次 */
void ML_OnIdleFromISR(void);   /* USART1_IRQHandler 里调用 */
/* ---------------- 发送 ---------------- */
/* 把 frame[0..len-1] 完整发出去。内部先等上一帧 DMA 结束，再拷进私有缓冲，
 * 所以调用方的 cmd[] 可以立刻复用；超时（默认 10ms）返回 false 并计入 tx_drop。
 * 形参带 volatile，是为了直接接受 motor_bsp.c 里那些 __IO static uint8_t cmd[]；
 * 普通 uint8_t 数组传进来会自动加上限定符，不需要强转。 */
bool Motor_Send(const volatile uint8_t *frame, uint16_t len);
/* ---------------- 接收 ---------------- */
bool ML_TakeFrame(ml_frame_t *out);   /* 非阻塞取一帧，无帧返回 false */
void ML_Flush(void);                  /* 清空接收队列（发新命令前丢弃陈旧应答） */
/* 阻塞等一帧：地址 == addr（addr 传 0 表示不校验）、功能码 == func、长度 == exp_len
 * （exp_len 传 0 表示不校验）。超时返回 ML_TIMEOUT 并计入 ack_timeout。 */
ml_status_t ML_WaitAck(uint8_t addr, uint8_t func, uint16_t exp_len,
                       ml_frame_t *out, uint32_t timeout_ms);
/* ---------------- 常用协议解析 ---------------- */
/* 0x36 读实时位置应答（8 字节）→ 角度，单位度，65536 计数/圈 */
bool ML_GetPosDeg(const ml_frame_t *f, float *deg);
/* 发 0x36 请求并等待应答，一次拿到角度 */
bool ML_ReadPosDeg(uint8_t addr, float *deg, uint32_t timeout_ms);
/* 等 0xFD + 0x9F「到达目标位置」帧（位置模式到位判断） */
bool ML_IsAtTarget(uint8_t addr, uint32_t timeout_ms);
/* ---------------- 统计 ---------------- */
ml_stats_t ML_Stats(void);
#endif /* CAR_MOTOR_LINK_H */