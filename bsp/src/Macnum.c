//
// Created by liangzihao on 2026/12/3.
//

#include "../inc/Macnum.h"

#include <stdint.h>

static Macnum_Config_t s_cfg =
{
    MACNUM_DEF_WHEEL_RADIUS,
    MACNUM_DEF_HALF_WHEELBASE,
    MACNUM_DEF_HALF_TRACK,
    MACNUM_DEF_GEAR_RATIO,
    MACNUM_DEF_MAX_MOTOR_RPM
};

const Macnum_Config_t *Macnum_GetConfig(void)
{
    return &s_cfg;
}

void Macnum_Solve(const Macnum_Vel_t *vel, float motor_rpm[MACNUM_WHEEL_NUM])
{
    float k;            /* (a+b)，自转力臂 */
    float to_rpm;       /* 轮子线速度(m/s) -> 电机转速(RPM) 的系数 */
    float vx, vy, wz;

    if (motor_rpm == NULL)
    {
        return;
    }

    if (vel == NULL)
    {
        motor_rpm[MACNUM_WHEEL_FL] = 0.0f;
        motor_rpm[MACNUM_WHEEL_FR] = 0.0f;
        motor_rpm[MACNUM_WHEEL_RL] = 0.0f;
        motor_rpm[MACNUM_WHEEL_RR] = 0.0f;
        return;
    }

    k      = s_cfg.half_wheelbase + s_cfg.half_track;
    to_rpm = 60.0f * s_cfg.gear_ratio / (MACNUM_TWO_PI * s_cfg.wheel_radius);

    vx = vel->vx;
    vy = vel->vy;
    wz = vel->wz;

    /* 标准 45° 辊子逆运动学；括号里是轮子着地点的线速度 */
    motor_rpm[MACNUM_WHEEL_FL] = (vx - vy - k * wz) * to_rpm;
    motor_rpm[MACNUM_WHEEL_FR] = (vx + vy + k * wz) * to_rpm;
    motor_rpm[MACNUM_WHEEL_RL] = (vx + vy - k * wz) * to_rpm;
    motor_rpm[MACNUM_WHEEL_RR] = (vx - vy + k * wz) * to_rpm;
}
void Macnum_Forward(const float motor_rpm[MACNUM_WHEEL_NUM], Macnum_Vel_t *vel)
{
    float w[MACNUM_WHEEL_NUM];
    float to_v;         /* 电机转速(RPM) -> 轮子线速度(m/s) 的系数 */
    float k;
    uint8_t i;

    if ((motor_rpm == NULL) || (vel == NULL))
    {
        return;
    }

    to_v = MACNUM_TWO_PI * s_cfg.wheel_radius / (60.0f * s_cfg.gear_ratio);

    for (i = 0u; i < MACNUM_WHEEL_NUM; i++)
    {
        w[i] = motor_rpm[i] * to_v;
    }

    vel->vx = 0.25f * ( w[MACNUM_WHEEL_FL] + w[MACNUM_WHEEL_FR]
                      + w[MACNUM_WHEEL_RL] + w[MACNUM_WHEEL_RR]);

    vel->vy = 0.25f * (-w[MACNUM_WHEEL_FL] + w[MACNUM_WHEEL_FR]
                      + w[MACNUM_WHEEL_RL] - w[MACNUM_WHEEL_RR]);

    k = s_cfg.half_wheelbase + s_cfg.half_track;
    if (k > MACNUM_MIN_K)
    {
        vel->wz = (-w[MACNUM_WHEEL_FL] + w[MACNUM_WHEEL_FR]
                   - w[MACNUM_WHEEL_RL] + w[MACNUM_WHEEL_RR]) / (4.0f * k);
    }
    else
    {
        vel->wz = 0.0f;                     /* 几何退化，自转项无定义 */
    }
}
void Macnum_Limit(float motor_rpm[MACNUM_WHEEL_NUM])
{
    float peak = 0.0f;
    float scale;
    uint8_t i;

    if (motor_rpm == NULL)
    {
        return;
    }

    /* 找四轮里绝对值最大的那个 */
    for (i = 0u; i < MACNUM_WHEEL_NUM; i++)
    {
        float a = (motor_rpm[i] >= 0.0f) ? motor_rpm[i] : -motor_rpm[i];

        if (a > peak)
        {
            peak = a;
        }
    }

    if (peak <= s_cfg.max_motor_rpm)
    {
        return;                             /* 没超限，原样返回 */
    }

    /* 四轮同乘一个系数：只缩小、不放大，方向与各轮比例都不变 */
    scale = s_cfg.max_motor_rpm / peak;
    for (i = 0u; i < MACNUM_WHEEL_NUM; i++)
    {
        motor_rpm[i] *= scale;
    }
}
