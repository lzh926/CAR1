//
// Created by liangzihao on 2026/12/3.
//

#ifndef CAR_MACNUM_H
#define CAR_MACNUM_H

#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>

#define MACNUM_DEF_WHEEL_RADIUS     0.050f   /* R  ：轮子半径，m        */
#define MACNUM_DEF_HALF_WHEELBASE   0.125f   /* a  ：半轴距，m          */
#define MACNUM_DEF_HALF_TRACK       0.100f   /* b  ：半轮距，m          */
#define MACNUM_DEF_GEAR_RATIO       1.0f     /* 减速比（直驱 = 1.0）    */
#define MACNUM_DEF_MAX_MOTOR_RPM    300.0f   /* 单轮电机转速上限，RPM   */

#define MACNUM_TWO_PI               6.283185307179586f
#define MACNUM_MIN_K                1.0e-6f  /* (a+b) 小于它时按 0 处理 */

/* ---------------------------- 轮子编号 ---------------------------- */
#define MACNUM_WHEEL_NUM    4
#define MACNUM_WHEEL_FL     2   /* 左前 */
#define MACNUM_WHEEL_FR     3  /* 右前 */
#define MACNUM_WHEEL_RL     1   /* 左后 */
#define MACNUM_WHEEL_RR     4   /* 右后 */

/* ---------------------------- 数据类型 ---------------------------- */

/* 整车速度需求，三个分量相互独立，可以任意叠加 */
typedef struct
{
    float vx;   /* 前后：  + 前进，- 后退          单位 m/s   */
    float vy;   /* 平移：  + 向左，- 向右          单位 m/s   */
    float wz;   /* 自转：  + 逆时针(左转)，- 顺时针  单位 rad/s */
} Macnum_Vel_t;

/* 车辆几何/传动参数。实际数据没定之前先用 Macnum_DefaultConfig() 的占位值 */
typedef struct
{
    float wheel_radius;     /* 轮子着地半径 R，m（含辊子外缘） */
    float half_wheelbase;   /* a：车体中心到前/后轮轴线的距离，m */
    float half_track;       /* b：车体中心到左/右轮中心线的距离，m */
    float gear_ratio;       /* 减速比：电机转 gear_ratio 圈，轮子转 1 圈（直驱填 1.0） */
    float max_motor_rpm;    /* 单轮电机转速上限，RPM（ZDT 速度模式量程 0~5000） */
} Macnum_Config_t;

/* ---------------------------- 参数接口 ---------------------------- */

/**
  * @brief  设置车辆参数
  * @param  cfg  新配置；传 NULL 等价于恢复默认值
  * @retval true 成功；false 参数非法（此时旧配置保持不变）
  * @note   非法条件：R<=0、a<0、b<0、gear<=0、max_rpm<=0 或 >5000
  */
bool Macnum_Init(const Macnum_Config_t *cfg);

/**
  * @brief  读取当前配置（只读指针，不要改它）
  */
const Macnum_Config_t *Macnum_GetConfig(void);

/* ---------------------------- 解算接口 ---------------------------- */

/**
  * @brief  逆运动学：整车速度 -> 四个电机的目标转速
  * @param  vel       整车速度需求；传 NULL 时四轮输出 0
  * @param  motor_rpm 输出，长度 MACNUM_WHEEL_NUM，顺序 FL/FR/RL/RR
  * @note   输出是电机轴 RPM（含减速比），正数 = 轮子向前滚；
  *         这里不做限幅，限幅请调用 Macnum_Limit()。
  */
void Macnum_Solve(const Macnum_Vel_t *vel, float motor_rpm[MACNUM_WHEEL_NUM]);

/**
  * @brief  正运动学：四个电机的转速 -> 整车速度（里程计/解算自检用）
  * @param  motor_rpm 输入，长度 MACNUM_WHEEL_NUM
  * @param  vel       输出；传 NULL 时只做校验不做输出
  * @note   输入若已经饱和，得到的是"车实际能达到的速度"，不是原始需求。
  */
void Macnum_Forward(const float motor_rpm[MACNUM_WHEEL_NUM], Macnum_Vel_t *vel);

/**
  * @brief  按 max_motor_rpm 等比限幅（只缩不放）
  * @param  motor_rpm 长度 MACNUM_WHEEL_NUM，原地修改
  * @note   四轮同乘一个系数，所以合成运动方向不变；不改变各轮的正负号。
  */
void Macnum_Limit(float motor_rpm[MACNUM_WHEEL_NUM]);

#endif //CAR_MACNUM_H
