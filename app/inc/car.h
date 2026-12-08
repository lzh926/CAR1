//
// Created by liangzihao on 2026/12/1.
//

#ifndef CAR_CAR_H
#define CAR_CAR_H
#include "../../bsp/inc/motor_bsp.h"
#include "../../bsp/inc/motor_link.h"
#include "../../bsp/inc/pi_link.h"
#define CAR_ACC             10u

/** 开机自检：上电让左前轮转 1 秒（实现见 app/src/car.c）。 */
void Car_BootSelfTest(void);

/** 循迹串口初始化：发 $0,0,1#，开 USART2 接收中断。 */
void Car_TraceInit(void);

#endif //CAR_CAR_H
