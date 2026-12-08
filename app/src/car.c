/**
  ******************************************************************************
  * @file    car.c
  * @brief   PI_APP v1.0 —— 树莓派命令应答程序（适配 E:\STMproject\CAR）
  *
  * 命令 → 应答（协议帧格式见 bsp/inc/pi_link.h）：
  *   WHEEL_MOVE   speed,direction,distance  麦轮平移  → 到位后 RESULT(0)
  *   WHEEL_ROTATE speed,angle               原地旋转  → 到位后 RESULT(0)
  *   ROD_MOVE / JAW_SWITCH / ROTATION_ROTATE          本车无此机构 → RESULT(1)
  *   速度 0 / 距离 0 但速度 0 / 在途未完成             → RESULT(1)
  *   距离 0（或行程不足 1 个脉冲）                     → 立即 RESULT(0)
  *
  * 运动执行方式（关键设计）：
  *   用 Emm_V5 位置模式 Emm_V5_Pos_Control(..., raF=0) 让驱动器自己闭环走到目标脉冲(该方式已证明不可行，现改为开环速度时间模式）
  *   应用层不逐周期下发速度。这样停位精度由驱动器保证，与主循环节拍无关；
  *   应用层只需在 100ms 的 TRACE 钩子里检查“是否该回 RESULT 了”。
  *   任何路径都保证回且只回一次 RESULT，链路不会永久卡在 Busy。
  ******************************************************************************
  */

#include "main.h"
#include "usart.h"

#include <string.h>

#include "../inc/car.h"
#include "../../bsp/inc/motor_bsp.h"
#include "../../bsp/inc/motor_link.h"
#include "../../bsp/inc/pi_link.h"

/* ==========================================================================
 * 1. 标定与调参（都可被 -D 覆盖；默认值按 yaw/麦轮小车常见参数给出）
 * ========================================================================== */

/** 轮子半径，mm（麦轮外径 100mm → 半径 50mm）。 */
#ifndef PI_APP_WHEEL_RADIUS_MM
#define PI_APP_WHEEL_RADIUS_MM      50.0f
#endif

/** 半轴距（前后轮到几何中心），mm。 */
#ifndef PI_APP_HALF_WHEELBASE_MM
#define PI_APP_HALF_WHEELBASE_MM   100.0f
#endif

/** 半轮距（左右轮到几何中心），mm。 */
#ifndef PI_APP_HALF_TRACK_MM
#define PI_APP_HALF_TRACK_MM       100.0f
#endif

/** 电机到轮子的减速比（直连 = 1.0）。 */
#ifndef PI_APP_GEAR_RATIO
#define PI_APP_GEAR_RATIO            1.0f
#endif

/**
 * @brief 位置模式下“电机转一圈”需要的脉冲数 —— 唯一需要实测标定的参数。
 *
 * Emm_V5 默认 16 细分：200 步/圈 × 16 = 3200 脉冲/圈（厂家例程同为 3200）。
 * 如果实测发现走远/走近整数倍，只改这里即可，例如改为 1600 / 6400。
 */
#ifndef PI_APP_PULSES_PER_REV
#define PI_APP_PULSES_PER_REV     3200.0f
#endif

/** 应用层允许的最大线速度，mm/s（协议上限 2550，这里保守限幅保护机械）。 */
#ifndef PI_APP_MAX_SPEED_MMPS
#define PI_APP_MAX_SPEED_MMPS     1000.0f
#endif

/** 单轮最大转速，RPM（Emm_V5 上限 5000，这里留余量）。 */
#ifndef PI_APP_MAX_MOTOR_RPM
#define PI_APP_MAX_MOTOR_RPM      3000.0f
#endif

/** 位置模式加速度档位（0 = 直接启动；10 与原 car.c 一致）。 */
#ifndef PI_APP_ACCEL
#define PI_APP_ACCEL                10u
#endif

/** 协议单位：speed 1LSB = 10 mm/s，distance 1LSB = 10 mm。 */
#define PI_APP_SPEED_UNIT_MMPS      10.0f
#define PI_APP_DIST_UNIT_MM         10.0f

/* 两帧之间必须留出的总线空闲时间。
 * 实车结论：0 ms（背靠背连发）时驱动器只解析第一帧，后面的全部丢弃；
 * 留 10 ms 即可稳定，留 300 ms 一定稳定。若出现“只有第一个轮子动”，
 * 把这里加大到 30 / 100 / 300 再试。 */
#ifndef PI_APP_FRAME_GAP_MS
#define PI_APP_FRAME_GAP_MS         10u
#endif

/** 原地旋转的角度标定系数（只乘 arc_mm，不影响平移）。
 *  1.0 = 按名义几何 (HALF_WHEELBASE + HALF_TRACK) 算。
 *  实测“转多了”就填小于 1：例如指令 30° 实际转了 90°，先填 0.3333 就能压回去，
 *  再去查根因（多半是轮径/传动比让实际轮速与命令差同一个倍数，那种情况平移也会同比例偏）。
 *  机械标定完成后应回到 1.0，不要在数上叠补丁。 */
#ifndef PI_APP_ROTATE_SCALE
#define PI_APP_ROTATE_SCALE         1.0f
#endif

/** 开机自检：上电先让左前轮转 1 s。
 *  目的只有一个 —— 现场出问题时能分清是“帧根本没发出去”还是“动作逻辑不对”：
 *    · 开机 FL 不转  → 发送路径/驱动器解析的问题，先查 Motor_Send 与接线；
 *    · 开机 FL 会转、树莓派下发的 MOVE 不动 → 问题在帧间隔或命令内容。
 *  正式比赛前置 0 即可。 */
#ifndef PI_APP_BOOT_SELFTEST
#define PI_APP_BOOT_SELFTEST            1
#endif

/**
 * @brief 预计完成时刻 = 理论时长 + EST_EXTRA_MS。
 *
 * 速度模式没有位置反馈，多给的每一毫秒都会变成多走的距离，
 * 旋转时就是多转的角度（Δθ = v × EST_EXTRA / R）。所以默认 0：
 * 停车精度靠 PiLink_AppPoll 的毫秒节拍，不靠加余量。
 * 现场若实测“总是差一点没到位”再加 10~30；若“总是转过头”就往 0 收。
 */
#define PI_APP_EST_EXTRA_MS          0u

/** 硬超时 = 理论时长 × TIMEOUT_FACTOR + TIMEOUT_EXTRA_MS（再夹到上下限）。 */
#define PI_APP_TIMEOUT_FACTOR     2000.0f
#define PI_APP_TIMEOUT_EXTRA_MS   1500u
#define PI_APP_TIMEOUT_MIN_MS     1000u
#define PI_APP_TIMEOUT_MAX_MS   120000u

/** 理论时长小于该值视为“原地不动”，直接算完成。
 *  2ms 在 R=200 时约 0.57°、轮子约 2mm；再小已经没有执行意义。
 *  原来是 20ms：1 格（1.40625°、4.9mm）在 300mm/s 时只要 16.4ms，
 *  会被整条吞掉却回 RESULT(0)，小角度微调根本发不出去。 */
#define PI_APP_MIN_MOVE_S           0.002f

/** 第一次收到运动命令时自动使能四个驱动器。 */
#ifndef PI_APP_ENABLE_ON_FIRST_MOVE
#define PI_APP_ENABLE_ON_FIRST_MOVE 1
#endif

/**
 * @brief 未安装机构（ROD / JAW / ROTATION）在心跳报文里上报的状态。
 *
 * 本车没有升降杆 / 夹爪 / 旋转台：上位机下发这三类命令会收到 RESULT(1)。
 * 但心跳 payload 的语义是“0 正常 / 1 故障或未配置”，严格的树莓派程序
 * （例如比赛用的 Zoom_AB）会把任意对象的 state=1 当成整车故障并中止任务：
 *
 *   [WARN] HEART 故障: ROD
 *   [ERROR] HEART 报告故障
 *   [ERROR] A/B 循迹中止
 *
 * 所以默认把这三个对象报成 0（“正常”），只影响心跳，不影响命令拒绝逻辑。
 * 需要“未配置 = 1”的严格语义时，用 -DPI_APP_HB_ABSENT_STATE=1 覆盖。
 */
#ifndef PI_APP_HB_ABSENT_STATE
#define PI_APP_HB_ABSENT_STATE      0u
#endif

/** TRACE 状态位含义（PiLink_AppGetTraceBits）。 */
#define PI_APP_TRACE_WHEEL_FAULT    0x01u   /* 最近一次动作超时/失败 */
#define PI_APP_TRACE_MOVING         0x02u   /* 正在执行动作 */

/* ==========================================================================
 * 2. 内部常量与状态
 * ========================================================================== */

#define PI_APP_WHEEL_NUM            4u
#define PI_APP_FL                    0u     /* 左前 */
#define PI_APP_FR                    1u     /* 右前 */
#define PI_APP_RL                    2u     /* 左后 */
#define PI_APP_RR                    3u     /* 右后 */

#define PI_APP_TAU            6.28318531f
#define PI_APP_QUARTER_TAU    1.57079633f

/** TRACE 断流超过该时间就上报 0（全白），避免上位机拿到陈旧值。 */
#define PI_APP_TRACE_TIMEOUT_MS  500u
/**
 * 四个驱动器的 ZDT 地址，**按轮位索引**：0=左前 FL，1=右前 FR，2=左后 RL，3=右后 RR。
 *
 * 本车实际接线：左前 = 2，右前 = 3，左后 = 1，右后 = 4。
 * （和原 car.c 的 1/2/3/4 不同，所以这里改成了下面的顺序）
 * 以后换接线只改这一行，别的都不用动。
 */
static const uint8_t s_wheel_addr[PI_APP_WHEEL_NUM] = { 2u, 3u, 1u, 4u };  /* FL, FR, RL, RR */

/**
 * @brief “轮子正转”对应的电机转向修正：+1 = 正转对应 CCW(dir=1)，-1 = 正转对应 CW(dir=0)。
 *
 * 原 car.c 用 {+1,-1,+1,-1}，即左轮正向接 CCW、右轮正向接 CW（镜像安装）。
 * 若整车方向反了（发前进却后退），把这一行四个符号全部取反即可。
 */
static const int8_t s_wheel_sign[PI_APP_WHEEL_NUM] = { -1, +1, -1, +1 };

/** 运动任务状态（同一时刻只允许一条命令在途）。 */
static bool     s_move_active;
static uint32_t s_move_tick_expected;   /* 预计完成时刻 */
static uint32_t s_move_tick_timeout;    /* 硬超时时刻 */

/** 轮组健康状态：最近一次动作是否超时/失败（心跳与 TRACE 会报出去）。 */
static bool     s_wheel_fault;

/** 是否已经发过使能命令。 */
static bool     s_wheels_enabled;

/** 已应答过的轮子位图（bit i = s_wheel_addr[i] 这一轮回过帧）。 */
static uint8_t  s_ack_mask;

/** 本轮运动收到的驱动器应答帧数（start_move 时清零）。 */
static uint8_t  s_rx_frames;

/** 本轮运动收到的位置命令(0xFD)应答帧数 —— 只认这个，用来判断“命令送到没有”。 */
static uint8_t  s_pos_frames;

/** 本轮运动收到了驱动器“拒绝执行”的应答（例如 0xE2 未使能）。 */
static bool     s_rx_rejected;

/** 使能命令的重发节拍：一帧丢了也能自动补，不会一上电就永久不动。 */
static uint32_t s_enable_tick;
static uint8_t  s_enable_tries;

/**
 * @brief cos(2πk/256) 的 Q15 查表，避免引入 libm（sinf/cosf）。
 *
 * 下标由角度线性映射得到，误差 ≤ 0.7°，对毫米级运动学足够。
 */
static const int16_t s_cos_q15[256] =
{
     32767,  32757,  32728,  32678,  32609,  32521,  32412,  32285,
     32137,  31971,  31785,  31580,  31356,  31113,  30852,  30571,
     30273,  29956,  29621,  29268,  28898,  28510,  28105,  27683,
     27245,  26790,  26319,  25832,  25329,  24811,  24279,  23731,
     23170,  22594,  22005,  21403,  20787,  20159,  19519,  18868,
     18204,  17530,  16846,  16151,  15446,  14732,  14010,  13279,
     12539,  11793,  11039,  10278,   9512,   8739,   7962,   7179,
      6393,   5602,   4808,   4011,   3212,   2410,   1608,    804,
         0,   -804,  -1608,  -2410,  -3212,  -4011,  -4808,  -5602,
     -6393,  -7179,  -7962,  -8739,  -9512, -10278, -11039, -11793,
    -12539, -13279, -14010, -14732, -15446, -16151, -16846, -17530,
    -18204, -18868, -19519, -20159, -20787, -21403, -22005, -22594,
    -23170, -23731, -24279, -24811, -25329, -25832, -26319, -26790,
    -27245, -27683, -28105, -28510, -28898, -29268, -29621, -29956,
    -30273, -30571, -30852, -31113, -31356, -31580, -31785, -31971,
    -32137, -32285, -32412, -32521, -32609, -32678, -32728, -32757,
    -32767, -32757, -32728, -32678, -32609, -32521, -32412, -32285,
    -32137, -31971, -31785, -31580, -31356, -31113, -30852, -30571,
    -30273, -29956, -29621, -29268, -28898, -28510, -28105, -27683,
    -27245, -26790, -26319, -25832, -25329, -24811, -24279, -23731,
    -23170, -22594, -22005, -21403, -20787, -20159, -19519, -18868,
    -18204, -17530, -16846, -16151, -15446, -14732, -14010, -13279,
    -12539, -11793, -11039, -10278,  -9512,  -8739,  -7962,  -7179,
     -6393,  -5602,  -4808,  -4011,  -3212,  -2410,  -1608,   -804,
         0,    804,   1608,   2410,   3212,   4011,   4808,   5602,
      6393,   7179,   7962,   8739,   9512,  10278,  11039,  11793,
     12539,  13279,  14010,  14732,  15446,  16151,  16846,  17530,
     18204,  18868,  19519,  20159,  20787,  21403,  22005,  22594,
     23170,  23731,  24279,  24811,  25329,  25832,  26319,  26790,
     27245,  27683,  28105,  28510,  28898,  29268,  29621,  29956,
     30273,  30571,  30852,  31113,  31356,  31580,  31785,  31971,
     32137,  32285,  32412,  32521,  32609,  32678,  32728,  32757,
};

/* ==========================================================================
 * 3. 小工具（无 libm 依赖）
 * ========================================================================== */

static float app_absf(float v)
{
    return (v < 0.0f) ? -v : v;
}

static float app_minf(float a, float b)
{
    return (a < b) ? a : b;
}

static float app_maxf(float a, float b)
{
    return (a > b) ? a : b;
}

/** @brief cos(rad)，rad 用查表 + 最近邻取整。 */
static float app_cosf(float rad)
{
    int32_t idx = (int32_t)(rad * (256.0f / PI_APP_TAU) + (rad >= 0.0f ? 0.5f : -0.5f));
    idx &= 0xFF;
    return (float)s_cos_q15[idx] / 32767.0f;
}

/** @brief sin(rad) = cos(rad - π/2)。 */
static float app_sinf(float rad)
{
    return app_cosf(rad - PI_APP_QUARTER_TAU);
}

/** @brief 轮子周长，mm。 */
static float wheel_circ_mm(void)
{
    return PI_APP_TAU * PI_APP_WHEEL_RADIUS_MM;
}

/** @brief 轮子线速度 mm/s → 电机 RPM（含减速比），并夹在 [1, MAX] 内。 */
static uint16_t mmps_to_rpm(float mmps)
{
    float rpm = mmps * 60.0f * PI_APP_GEAR_RATIO / wheel_circ_mm();
    if (rpm > PI_APP_MAX_MOTOR_RPM)
    {
        rpm = PI_APP_MAX_MOTOR_RPM;
    }
    if (rpm < 1.0f)
    {
        rpm = 1.0f;
    }
    return (uint16_t)(rpm + 0.5f);
}

/** @brief 轮子行程 mm → 位置模式脉冲数。 */
/** @brief 两帧之间必须留出的总线空闲时间（实车实测：不能背靠背连发）。 */
static void frame_gap(void)
{
    HAL_Delay(PI_APP_FRAME_GAP_MS);
}

static uint32_t __attribute__((unused)) mm_to_pulses(float mm)
{
    float pulses = mm * PI_APP_PULSES_PER_REV * PI_APP_GEAR_RATIO / wheel_circ_mm();
    if (pulses < 0.0f)
    {
        pulses = 0.0f;
    }
    if (pulses > 4294967040.0f)
    {
        pulses = 4294967040.0f;
    }
    return (uint32_t)(pulses + 0.5f);
}

/** @brief “轮子正转/反转” → Emm_V5 的 dir 位（0=CW，1=CCW）。 */
static uint8_t wheel_dir(uint8_t wheel, bool forward)
{
    bool ccw;

    if (s_wheel_sign[wheel] >= 0)
    {
        ccw = forward;
    }
    else
    {
        ccw = !forward;
    }

    return ccw ? 1u : 0u;
}

/* --------------------------------------------------------------------------
 * 驱动器应答检查
 *
 * 为什么要有这一节：
 *   Emm_V5_Pos_Control() 是“发出去就返回”的 void 函数，主循环从来没读过
 *   USART1 上的驱动器应答。于是 app_tick() 只能按“预计时长到了”回
 *   RESULT(0)——电机到底动没动、驱动器有没有收到命令，固件一概不知。
 *   2026-12-05 的实车日志就是这样：12 条 WHEEL/MOVE 全是 code=0，轮子却没动。
 *
 * 现在：每个节拍都用 ML_TakeFrame() 把应答读走并分类
 *   - 成功应答：<addr> FD 02 6B（收到位置命令）/ FD 9F 6B（走到目标）
 *               或 <addr> F3 02 6B（收到使能命令）
 *   - 拒绝应答：上面的形状但状态码不是 02/9F（例如 E2 = 未使能、E3 = 参数非法）
 * 一轮运动里一个应答都没收到（或收到拒绝），就回 RESULT(1)，让它和
 * “真的动了”区分开。
 * -------------------------------------------------------------------------- */

/** 是否检查驱动器应答。1 = 收不到应答就报 RESULT(1)。 */
#ifndef PI_APP_MOTOR_ACK_CHECK
#define PI_APP_MOTOR_ACK_CHECK      0
#endif

/** 使能命令的重发间隔（ms）与最多重发轮数。 */
#ifndef PI_APP_ENABLE_RETRY_MS
#define PI_APP_ENABLE_RETRY_MS      200u
#endif
#ifndef PI_APP_ENABLE_MAX_TRIES
#define PI_APP_ENABLE_MAX_TRIES     5u
#endif

/** @brief 把一帧驱动器应答归类进统计（只认使能 F3 / 位置 FD 的应答）。 */
static void motor_note_frame(const ml_frame_t *f)
{
    uint8_t addr = 0u;
    uint8_t func;
    uint8_t status;
    uint8_t i;

    if ((f->len < 3u) || (f->raw[f->len - 1u] != 0x6Bu))
    {
        return;     /* 帧尾不是 0x6B：不是驱动器应答 */
    }

    if (f->len == 3u)
    {
        func   = f->raw[0];
        status = f->raw[1];
    }
    else if (f->len == 4u)
    {
        addr   = f->raw[0];
        func   = f->raw[1];
        status = f->raw[2];
    }
    else
    {
        return;     /* 8 字节的读位置应答等，本层不关心 */
    }

    if ((func != 0xF3u) && (func != 0xFDu))
    {
        return;
    }

    if (s_rx_frames < 0xFFu)
    {
        s_rx_frames++;
    }

    if (func == 0xFDu)
    {
        /* 只有位置命令(0xFD)的应答才能证明“这一步运动命令真的送到了”。
         * 使能应答(0xF3)也占 s_rx_frames，不单独计数的话，使能成功就能
         * 冒充运动成功，check=1 就成了摆设。 */
        if (s_pos_frames < 0xFFu)
        {
            s_pos_frames++;
        }
    }

    if ((status != 0x02u) && (status != 0x9Fu))
    {
        s_rx_rejected = true;   /* 驱动器明确拒绝：未使能 / 参数非法 */
    }

    for (i = 0u; i < PI_APP_WHEEL_NUM; i++)
    {
        if (s_wheel_addr[i] == addr)
        {
            s_ack_mask |= (uint8_t)(1u << i);
        }
    }
}

/** @brief 非阻塞读走驱动器应答（接收队列只有 8 帧，必须每拍都取）。 */
static void motor_rx_poll(void)
{
    ml_frame_t f;

    while (ML_TakeFrame(&f))
    {
        motor_note_frame(&f);
    }
}

/**
 * @brief 使能四个驱动器。
 *
 * 原实现只发一轮、发完就置 s_wheels_enabled，万一第一帧在总线上丢了，
 * 之后所有位置命令都会被驱动器以“未使能”拒绝，而固件毫无察觉。
 * 现在：只对“还没应答过”的轮子重发，最多 PI_APP_ENABLE_MAX_TRIES 轮。
 */
static void wheels_enable_all(void)
{
    uint8_t i;
    bool    sent = false;

    if (s_wheels_enabled)
    {
        return;
    }

    if ((s_enable_tries > 0u) &&
        ((HAL_GetTick() - s_enable_tick) < PI_APP_ENABLE_RETRY_MS))
    {
        return;     /* 还没到重发时刻 */
    }

    for (i = 0u; i < PI_APP_WHEEL_NUM; i++)
    {
        if ((s_ack_mask & (uint8_t)(1u << i)) != 0u)
        {
            continue;   /* 该轮已经在总线上应答过，不必再发使能 */
        }

        Emm_V5_En_Control(s_wheel_addr[i], true, false);
        frame_gap();
        sent = true;
    }

    if (!sent)
    {
        s_wheels_enabled = true;    /* 四轮都应答过 */
        return;
    }

    s_enable_tick = HAL_GetTick();
    s_enable_tries++;

    if (s_enable_tries >= PI_APP_ENABLE_MAX_TRIES)
    {
        s_wheels_enabled = true;    /* 不再纠缠，交给应答检查报故障 */
    }
}

/* ==========================================================================
 * 4. 动作收尾与节拍
 * ========================================================================== */

/** @brief 结束当前运动任务并回 RESULT（code：0 成功 / 1 失败）。 */
static void finish_move(uint8_t code)
{
    uint8_t i;

    if (!s_move_active)
    {
        return;
    }

    s_move_active = false;

    s_wheel_fault = (code != 0u);

    /* 速度模式必须显式停车：驱动器只有收到 FE 98 00 才会停。
     * 成功和失败都要停，否则车会一直开下去。 */
    for (i = 0u; i < PI_APP_WHEEL_NUM; i++)
    {
        Emm_V5_Stop_Now(s_wheel_addr[i], false);
        frame_gap();
    }

    /* 这是应用层唯一的“结案”出口：链接层的在途标志在这里被清掉。
     * 即使返回值是 false（例如链路层已被复位），也不会把状态机卡住。 */
    (void)PiLink_ReplyResult(code);
}

/**
 * @brief 应用层节拍：检查在途动作是否到期。
 *
 * 由 PiLink_AppPoll 在主循环里每轮调用（最快 1ms 一次），100ms 的 TRACE 和
 * 500ms 的心跳只是兜底。速度模式下“停车”完全靠这里的到期判断，节拍越密，
 * 实际行程越接近理论值（100ms 的节拍在 300mm/s 时能让每条命令多走 30mm）。
 */
static void app_tick(void)
{
    /* 先收走驱动器应答：接收队列只有 8 帧，不勤取就会丢，也就永远判不出故障 */
    motor_rx_poll();

    if (!s_move_active)
    {
        return;
    }

    /* 运动过程中如果使能还没确认，按节拍重发（最多 PI_APP_ENABLE_MAX_TRIES 轮） */
    if (!s_wheels_enabled)
    {
        wheels_enable_all();
    }

    if ((int32_t)(HAL_GetTick() - s_move_tick_expected) >= 0)
    {
        uint8_t code = 0u;

#if (PI_APP_MOTOR_ACK_CHECK != 0)
        /* 一个应答都没收到 = 命令根本没送到驱动器（总线/ID/固件/使能）；
         * 收到拒绝应答 = 驱动器收到了但不执行。两种都不许报成功。 */
        if ((s_pos_frames == 0u) || s_rx_rejected)
        {
            code = 1u;
        }
#endif
        finish_move(code);
        return;
    }

    if ((int32_t)(HAL_GetTick() - s_move_tick_timeout) >= 0)
    {
        finish_move(1u);
    }
}

/**
 * @brief 主循环节拍钩子：PiLink_Poll 每轮调用一次（最快 1ms 一次）。
 *
 * 速度模式没有位置反馈，行程准确度 = 计时准确度。只靠 100ms 的 TRACE 节拍，
 * 停车会比理论时刻晚 0~100ms，300mm/s 时多走约 30mm（旋转多转约 8.6°）。
 * 放在主循环里跑，停车误差就只剩几毫秒。
 */
void PiLink_AppPoll(void)
{
    app_tick();
}

/* ==========================================================================
 * 5. 运动指令实现
 * ========================================================================== */

/**
 * @brief 按“每轮行程 + 每轮线速度”统一下发位置模式命令。
 *
 * @param travel_mm  有符号行程，正 = 轮子正转方向（mm）
 * @param speed_mmps 每轮线速度，非负（mm/s）
 *
 * 四轮理论用时相同（行程/速度之比一致），取最大者作为运动时长；
 * 若某轮速度为 0（例如 45° 平移时两个轮子静止），则不给它下发命令。
 */
static pi_link_cmd_result_t start_move(const float travel_mm[PI_APP_WHEEL_NUM],
                                       const float speed_mmps[PI_APP_WHEEL_NUM])
{
    uint8_t  i;
    uint8_t  sent = 0u;
    float    dur_s = 0.0f;
    uint32_t now;
    uint32_t est_ms;
    uint32_t timeout_ms;

    for (i = 0u; i < PI_APP_WHEEL_NUM; i++)
    {
        if (speed_mmps[i] > 0.01f)
        {
            dur_s = app_maxf(dur_s, app_absf(travel_mm[i]) / speed_mmps[i]);
        }
    }

    if (dur_s < PI_APP_MIN_MOVE_S)
    {
        return PI_CMD_DONE;
    }

    /* 先把上一轮残留的应答收干净、清空队列，再重置本轮统计，
     * 这样 s_rx_frames 只反映“这一轮命令有没有被驱动器应答”。 */
    motor_rx_poll();
    ML_Flush();
    s_rx_frames   = 0u;
    s_pos_frames  = 0u;
    s_rx_rejected = false;

    wheels_enable_all();

    now = HAL_GetTick();        /* 计时零点 = 第一条速度帧发出的时刻 */

    for (i = 0u; i < PI_APP_WHEEL_NUM; i++)
    {
        if (speed_mmps[i] <= 0.01f)
        {
            continue;   /* 该轮不需要动（麦轮横移时的从动轮） */
        }

        Emm_V5_Vel_Control(s_wheel_addr[i],
                           wheel_dir(i, travel_mm[i] >= 0.0f),
                           mmps_to_rpm(speed_mmps[i]),
                           0u,      /* acc = 0：直接到目标转速，起停最干脆 */
                           false);  /* 立即执行，不等同步标志 */
        frame_gap();
        sent++;
    }

    if (sent == 0u)
    {
        return PI_CMD_DONE;
    }

    /* 速度模式靠时间保证行程：dur_s 就是理论用时，EXTRA 默认 0。
     * 驱动器到点不会自己停，停车由 app_tick 到期后调用 finish_move() 完成。 */
    est_ms     = (uint32_t)(dur_s * 1000.0f) + PI_APP_EST_EXTRA_MS;
    timeout_ms = est_ms + 800u;

    if (timeout_ms < PI_APP_TIMEOUT_MIN_MS)
    {
        timeout_ms = PI_APP_TIMEOUT_MIN_MS;
    }
    if (timeout_ms > PI_APP_TIMEOUT_MAX_MS)
    {
        timeout_ms = PI_APP_TIMEOUT_MAX_MS;
    }

    s_move_active        = true;
    /* 速度帧是一条条发的（每条前留 frame_gap），最后一轮比第一条晚 (sent-1)×gap。
     * 这里补一半：四轮的平均行程误差被拉回 0 附近，而不是整体多跑。 */
    s_move_tick_expected = now + est_ms +
                           ((uint32_t)(sent - 1u) * PI_APP_FRAME_GAP_MS) / 2u;
    s_move_tick_timeout  = now + timeout_ms;

    return PI_CMD_ACCEPT;
}

/**
 * @brief WHEEL_MOVE：麦轮平移。
 *
 * payload = speed, direction, distance
 *   speed     : 1LSB = 10 mm/s
 *   direction : 0~255 映射 0~2π，0 = 车头正前方，64 = 车体左侧
 *   distance  : 1LSB = 10 mm（沿 direction 的直线位移）
 */
static pi_link_cmd_result_t do_wheel_move(uint8_t speed_code, uint8_t dir_code,
                                          uint8_t dist_code)
{
    float   speed_mmps[PI_APP_WHEEL_NUM];
    float   travel_mm[PI_APP_WHEEL_NUM];
    float   v;
    float   theta;
    float   vx;
    float   vy;
    float   wheel_v[PI_APP_WHEEL_NUM];
    float   dist_mm;
    uint8_t i;

    if (dist_code == 0u)
    {
        return PI_CMD_DONE;              /* 原地不动，直接成功 */
    }
    if (speed_code == 0u)
    {
        return PI_CMD_REJECT;            /* 有位移但速度为 0，动不了 */
    }

    dist_mm = (float)dist_code * PI_APP_DIST_UNIT_MM;
    v = app_minf((float)speed_code * PI_APP_SPEED_UNIT_MMPS, PI_APP_MAX_SPEED_MMPS);
    if (v < 1.0f)
    {
        return PI_CMD_REJECT;
    }

    /* 车体系：direction 从 +x 起算、逆时针为正（0 前 / 64 左 / 128 后 / 192 右）。 */
    theta = (float)dir_code * (PI_APP_TAU / 256.0f);
    vx = v * app_cosf(theta);
    vy = v * app_sinf(theta);

    /* 麦轮逆解（与原 Macnum.c 同一套公式，但修正了它越界写 rpm[4] 的下标问题）。 */
    wheel_v[PI_APP_FL] = vx - vy;
    wheel_v[PI_APP_FR] = vx + vy;
    wheel_v[PI_APP_RL] = vx + vy;
    wheel_v[PI_APP_RR] = vx - vy;

    for (i = 0u; i < PI_APP_WHEEL_NUM; i++)
    {
        speed_mmps[i] = app_absf(wheel_v[i]);
        travel_mm[i]  = wheel_v[i] * (dist_mm / v);
    }

    return start_move(travel_mm, speed_mmps);
}

/**
 * @brief WHEEL_ROTATE：原地旋转。
 *
 * payload = speed, angle
 *   speed : 1LSB = 10 mm/s，解释为“轮子切向线速度”
 *   angle : 带符号角度编码，1 格 = 360/256 = 1.40625°
 *             0   ~ 127 → 逆时针（左转） 0 ~ 178.6°
 *             128 ~ 255 → 顺时针（右转） (256-angle) × 1.40625°
 *           整圈 360° 在单字节里没有位置（256 溢出成 0），转整圈请发两次 128。
 *
 * 语义等价于 int8 补码，这里显式写成“≥128 取 256-angle”，
 * 上位机按同样规则编码，就不会再出现“右转 30° 变成左转 330°”。
 */
static pi_link_cmd_result_t do_wheel_rotate(uint8_t speed_code, uint8_t ang_code)
{
    float   speed_mmps[PI_APP_WHEEL_NUM];
    float   travel_mm[PI_APP_WHEEL_NUM];
    float   v;
    float   arc_mm;
    int16_t units;      /* 有符号格数：正 = 逆时针（左转），负 = 顺时针（右转） */

    /* 0..127 左转，128..255 右转；码 0 落在 0 上，即“不动”。 */
    if (ang_code < 128u)
    {
        units = (int16_t)ang_code;
    }
    else
    {
        units = (int16_t)((int32_t)ang_code - 256);   /* = -(256 - ang_code) */
    }

    if (units == 0)
    {
        return PI_CMD_DONE;
    }
    if (speed_code == 0u)
    {
        return PI_CMD_REJECT;
    }

    v = app_minf((float)speed_code * PI_APP_SPEED_UNIT_MMPS, PI_APP_MAX_SPEED_MMPS);
    if (v < 1.0f)
    {
        return PI_CMD_REJECT;
    }

    /* 逆时针旋转时：左轮后退、右轮前进（与原 Macnum 公式 wz>0 的方向一致）。
     * units 带符号，arc_mm 为负时下面四行自动变成右转。 */
    arc_mm = ((float)units * (PI_APP_TAU / 256.0f)) *
             (PI_APP_HALF_WHEELBASE_MM + PI_APP_HALF_TRACK_MM) * PI_APP_ROTATE_SCALE;

    travel_mm[PI_APP_FL] = -arc_mm;
    travel_mm[PI_APP_FR] = +arc_mm;
    travel_mm[PI_APP_RL] = -arc_mm;
    travel_mm[PI_APP_RR] = +arc_mm;

    speed_mmps[PI_APP_FL] = v;
    speed_mmps[PI_APP_FR] = v;
    speed_mmps[PI_APP_RL] = v;
    speed_mmps[PI_APP_RR] = v;

    return start_move(travel_mm, speed_mmps);
}

/* ==========================================================================
 * 6. PI_LINK 应用层钩子（覆盖 bsp/src/pi_link.c 里的弱实现）
 * ========================================================================== */

pi_link_cmd_result_t PiLink_AppHandleCommand(uint8_t object, uint8_t type,
                                             const uint8_t *payload, uint8_t len)
{
    /* 先收尾上一条已到期的动作（正常路径下 PiLink 已经在 Trace 里收过，
     * 这里只是兜底，防止 100ms 节拍被长帧打断时漏判）。 */
    app_tick();

    if (payload == NULL)
    {
        return PI_CMD_REJECT;
    }

    if (object == PI_OBJ_WHEEL)
    {
        if ((type == PI_WHEEL_MOVE) && (len == 3u))
        {
            return do_wheel_move(payload[0], payload[1], payload[2]);
        }
        if ((type == PI_WHEEL_ROTATE) && (len == 2u))
        {
            return do_wheel_rotate(payload[0], payload[1]);
        }
        return PI_CMD_REJECT;
    }

    /* 本车没有升降杆 / 夹爪 / 旋转台：明确回失败，别让树莓派等超时。 */
    return PI_CMD_REJECT;
}

uint8_t PiLink_AppHeartbeatState(uint8_t object)
{
    app_tick();

    switch (object)
    {
        case PI_OBJ_WHEEL:
            return s_wheel_fault ? 1u : 0u;

        case PI_OBJ_RPI:
            return 0u;

        default:
            /* ROD / JAW / ROTATION：本车无此机构。
             * 默认报 0（正常），否则严格的树莓派程序会把它判成整车故障并中止循迹，
             * 详见文件顶部 PI_APP_HB_ABSENT_STATE 的说明。 */
            return (uint8_t)PI_APP_HB_ABSENT_STATE;
    }
}

/* ==========================================================================
 * 8. 循迹：USART2 中断收 $D 帧 → 8 位位图
 *
 * 模块协议（见 8 路巡线例程）：
 *   上电先发 $0,0,1# 进入数字模式，之后连续上报：
 *   $D,x1:0,x2:0,x3:0,x4:0,x5:0,x6:0,x7:0,x8:0#
 *   固定 43 字节，x1 最左、x8 最右；模块原始值 0=黑线、1=白底。
 * 协议要求 bit0=x1、bit7=x8、1=压黑线，所以只有原始电平为 0 的通道才置 1。
 * ========================================================================== */

#define TRACE_CMD_PERIOD_MS   1000u

/* 模块原始电平：0 = 压黑线，1 = 白底。
 * 协议要求 1 = 压黑线，所以这里必须填 0；填 1 会把黑白整体报反。 */
#define TRACE_RAW_BLACK_LEVEL 0u

static volatile uint8_t  s_trace_bits;   /* 最新 8 路位图，协议语义 */
static volatile uint32_t s_trace_tick;   /* 最近一次完整帧的时间 */
static volatile bool     s_trace_ok;     /* 是否收到过完整帧 */
static char              s_trace_line[48];
static uint8_t           s_trace_len;
static uint32_t          s_trace_cmd_tick;

static void trace_send_cmd(void)
{
    static const uint8_t cmd[7] = { '$', '0', ',', '0', ',', '1', '#' };

    (void)HAL_UART_Transmit(&huart2, (uint8_t *)cmd, 7u, 5u);
    s_trace_cmd_tick = HAL_GetTick();
}

static void trace_parse_line(void)
{
    uint8_t bits = 0u;
    uint8_t i;

    /* $D,x1:0,x2:0,x3:0,x4:0,x5:0,x6:0,x7:0,x8:0# 共 43 字节 */
    if ((s_trace_len != 43u) || (s_trace_line[0] != '$') ||
        (s_trace_line[1] != 'D') || (s_trace_line[42] != '#')) {
        return;
    }

    for (i = 0u; i < 8u; i++) {
        uint8_t level = (uint8_t)(s_trace_line[6u + (i * 5u)] - '0');

        if (level > 1u) {
            return;
        }
        if (level == TRACE_RAW_BLACK_LEVEL) {
            bits |= (uint8_t)(1u << i);   /* bit0=x1 最左，bit7=x8 最右 */
        }
    }

    s_trace_bits = bits;
    s_trace_tick = HAL_GetTick();
    s_trace_ok   = true;
}

void Car_TraceInit(void)
{
    s_trace_len = 0u;
    s_trace_ok  = false;

    HAL_NVIC_SetPriority(USART2_IRQn, 1u, 0u);
    HAL_NVIC_ClearPendingIRQ(USART2_IRQn);
    HAL_NVIC_EnableIRQ(USART2_IRQn);

    /* 关键：HAL_UART_Init 只开 TE/RE，不会开 RXNEIE。
     * 本工程不走 HAL_UART_Receive_IT，必须自己打开 RXNE 中断，
     * 否则 USART2_IRQHandler 永远不会进，Pi 只能收到超时后的 0x00。 */
    __HAL_UART_ENABLE_IT(&huart2, UART_IT_RXNE);

    trace_send_cmd();
}

/**
 * @brief USART2 接收中断：逐字节拼 $...#，整帧到了再解析。
 *
 * 直接读寄存器，不走 HAL_UART_Receive_IT：pi_link.c 的
 * HAL_UART_RxCpltCallback 只服务 USART3，别去抢它的回调。
 */
void USART2_IRQHandler(void)
{
    uint32_t sr = USART2->SR;
    uint8_t  byte;

    if ((sr & (USART_SR_RXNE | USART_SR_ORE | USART_SR_FE |
               USART_SR_NE | USART_SR_PE)) == 0u) {
        return;
    }

    byte = (uint8_t)(USART2->DR & 0xFFu);   /* 读 DR 清 RXNE/ORE/FE/NE/PE */

    if ((sr & USART_SR_RXNE) == 0u) {
        return;                             /* 只有错误标志 */
    }

    if (byte == '$') {                      /* 帧头：无条件重新同步 */
        s_trace_line[0] = '$';
        s_trace_len = 1u;
        return;
    }

    if (s_trace_len == 0u) {
        return;                             /* 还没见到 '$' */
    }

    if (s_trace_len < (uint8_t)(sizeof(s_trace_line) - 1u)) {
        s_trace_line[s_trace_len++] = (char)byte;
    } else {
        s_trace_len = 0u;                   /* 超长，丢帧 */
        return;
    }

    if (byte == '#') {
        trace_parse_line();
        s_trace_len = 0u;
    }
}

static void trace_service(void)
{
    uint32_t now = HAL_GetTick();

    /* 超过 1 秒没有完整帧：重发模式命令，模块掉电/复位后能自愈 */
    if ((!s_trace_ok || ((uint32_t)(now - s_trace_tick) >= TRACE_CMD_PERIOD_MS)) &&
        ((uint32_t)(now - s_trace_cmd_tick) >= TRACE_CMD_PERIOD_MS)) {
        trace_send_cmd();
    }
}

bool PiLink_AppGetTraceBits(uint8_t *bits)
{
    if (bits == NULL) return false;

    app_tick();          /* 交付版里这句别删：它负责判运动完成、回 RESULT */
    trace_service();

    if (!s_trace_ok ||
        ((uint32_t)(HAL_GetTick() - s_trace_tick) >= PI_APP_TRACE_TIMEOUT_MS)) {
        return false;    /* 返回 false → pi_link 发 0（全白） */
    }

    *bits = s_trace_bits;
    return true;         /* 返回 true → pi_link 发一帧 TRACE，payload 就是这个字节 */
}

/* ==========================================================================
 * 9. 开机自检（现场分诊用，正式比赛前把 PI_APP_BOOT_SELFTEST 置 0）
 * ========================================================================== */

#if (PI_APP_BOOT_SELFTEST != 0)
/**
 * @brief 上电后让左前轮单独转 1 秒，走的是和正式流程完全相同的发送路径。
 *
 * 为什么放在 main 的初始化之后、进 while 之前：
 *   此时串口、DMA 接收、PI 链路都已就绪，但还没有任何上位机命令，
 *   转与不转只取决于“Motor_Send 出去的帧驱动器认不认”。
 */
void Car_BootSelfTest(void)
{
    uint32_t t0;

    HAL_Delay(1500u);                                   /* 等驱动器上电自检 */

    Emm_V5_En_Control(s_wheel_addr[0], true, false);    /* FL 使能 */
    frame_gap();
    Emm_V5_Vel_Control(s_wheel_addr[0], 0u, 50u, 0u, false);   /* 50 rpm 正转 */

    t0 = HAL_GetTick();

    while ((HAL_GetTick() - t0) < 1000u)
    {
    }

    Emm_V5_Stop_Now(s_wheel_addr[0], false);            /* 5 字节停车帧 */
    frame_gap();
}
#else
void Car_BootSelfTest(void)
{
}
#endif
/************************ (C) COPYRIGHT *****END OF FILE**********************/
