//
// Created by liangzihao on 2026/11/30.
//

#include "../inc/motor_bsp.h"
#include "../../bsp/inc/motor_link.h"
/**********************************************************
*** 触发动作命令
**********************************************************/
/**
  * @brief    触发编码器校准
  * @param    addr  ：电机地址
  * @retval   地址 + 功能码 + 命令状态 + 校验字节
  */
void Emm_V5_Trig_Encoder_Cal(uint8_t addr)
{
    __IO static uint8_t cmd[16] = {0};

    // 装载命令
    cmd[0] =  addr;                       // 地址
    cmd[1] =  0x06;                       // 功能码
    cmd[2] =  0x45;                       // 辅助码
    cmd[3] =  0x6B;                       // 校验字节

    // 发送命令
    Motor_Send(cmd, 4);
}
/**
  * @brief    将当前位置清零
  * @param    addr  ：电机地址
  * @retval   地址 + 功能码 + 命令状态 + 校验字节
  */
void Emm_V5_Reset_CurPos_To_Zero(uint8_t addr)
{
    __IO static uint8_t cmd[16] = {0};

    // 装载命令
    cmd[0] =  addr;                       // 地址
    cmd[1] =  0x0A;                       // 功能码
    cmd[2] =  0x6D;                       // 辅助码
    cmd[3] =  0x6B;                       // 校验字节

    // 发送命令
    Motor_Send(cmd, 4);
}
/**
  * @brief    解除堵转保护
  * @param    addr  ：电机地址
  * @retval   地址 + 功能码 + 命令状态 + 校验字节
  */
void Emm_V5_Reset_Clog_Pro(uint8_t addr)
{
    __IO static uint8_t cmd[16] = {0};

    // 装载命令
    cmd[0] =  addr;                       // 地址
    cmd[1] =  0x0E;                       // 功能码
    cmd[2] =  0x52;                       // 辅助码
    cmd[3] =  0x6B;                       // 校验字节

    // 发送命令
    Motor_Send(cmd, 4);
}
/**
  * @brief    恢复出厂设置
  * @param    addr  ：电机地址
  * @retval   地址 + 功能码 + 命令状态 + 校验字节
  */
void Emm_V5_Restore_Motor(uint8_t addr)
{
    __IO static uint8_t cmd[16] = {0};

    // 装载命令
    cmd[0] =  addr;                       // 地址
    cmd[1] =  0x0F;                       // 功能码
    cmd[2] =  0x5F;                       // 辅助码
    cmd[3] =  0x6B;                       // 校验字节

    // 发送命令
    Motor_Send(cmd, 4);
}
/**
  * @brief    使能信号控制
  * @param    addr  ：电机地址
  * @param    state ：使能状态     ，true为使能电机，false为关闭电机
  * @param    snF   ：多机同步标志 ，false为不启用，true为启用
  * @retval   地址 + 功能码 + 命令状态 + 校验字节
  */
void Emm_V5_En_Control(uint8_t addr, bool state, bool snF)
{
    __IO static uint8_t cmd[16] = {0};

    // 装载命令
    cmd[0] =  addr;                       // 地址
    cmd[1] =  0xF3;                       // 功能码
    cmd[2] =  0xAB;                       // 辅助码
    cmd[3] =  (uint8_t)state;             // 使能状态
    cmd[4] =  snF;                        // 多机同步运动标志
    cmd[5] =  0x6B;                       // 校验字节

    // 发送命令
    Motor_Send(cmd, 6);
}
/**
  * @brief    速度模式
  * @param    addr：电机地址
  * @param    dir ：方向       ，0为CW，其余值为CCW
  * @param    vel ：速度       ，范围0 - 5000RPM
  * @param    acc ：加速度     ，范围0 - 255，注意：0是直接启动
  * @param    snF ：多机同步标志，false为不启用，true为启用
  * @retval   地址 + 功能码 + 命令状态 + 校验字节
  */
void Emm_V5_Vel_Control(uint8_t addr, uint8_t dir, uint16_t vel, uint8_t acc, bool snF)
{
    __IO static uint8_t cmd[16] = {0};

    // 装载命令
    cmd[0] =  addr;                       // 地址
    cmd[1] =  0xF6;                       // 功能码
    cmd[2] =  dir;                        // 方向
    cmd[3] =  (uint8_t)(vel >> 8);        // 速度(RPM)高8位字节
    cmd[4] =  (uint8_t)(vel >> 0);        // 速度(RPM)低8位字节
    cmd[5] =  acc;                        // 加速度，注意：0是直接启动
    cmd[6] =  snF;                        // 多机同步运动标志
    cmd[7] =  0x6B;                       // 校验字节

    // 发送命令
    Motor_Send(cmd, 8);
}
/**
  * @brief    位置模式
  * @param    addr：电机地址
  * @param    dir ：方向        ，0为CW，其余值为CCW
  * @param    vel ：速度(RPM)   ，范围0 - 5000RPM
  * @param    acc ：加速度      ，范围0 - 255，注意：0是直接启动
  * @param    clk ：脉冲数      ，范围0- (2^32 - 1)个
  * @param    raF ：运动标志，0为相对上一输入目标位置进行相对位置运动，1为绝对值运动，2相对当前电机实时位置进行相对位置运动
  * @param    snF ：多机同步标志 ，false为不启用，true为启用
  * @retval   地址 + 功能码 + 命令状态 + 校验字节
  */
void Emm_V5_Pos_Control(uint8_t addr, uint8_t dir, uint16_t vel, uint8_t acc, uint32_t clk, uint8_t raF, bool snF)
{
    __IO static uint8_t cmd[16] = {0};

    // 装载命令
    cmd[0]  =  addr;                      // 地址
    cmd[1]  =  0xFD;                      // 功能码
    cmd[2]  =  dir;                       // 方向
    cmd[3]  =  (uint8_t)(vel >> 8);       // 速度(RPM)高8位字节
    cmd[4]  =  (uint8_t)(vel >> 0);       // 速度(RPM)低8位字节
    cmd[5]  =  acc;                       // 加速度，注意：0是直接启动
    cmd[6]  =  (uint8_t)(clk >> 24);      // 脉冲数(bit24 - bit31)
    cmd[7]  =  (uint8_t)(clk >> 16);      // 脉冲数(bit16 - bit23)
    cmd[8]  =  (uint8_t)(clk >> 8);       // 脉冲数(bit8  - bit15)
    cmd[9]  =  (uint8_t)(clk >> 0);       // 脉冲数(bit0  - bit7 )
    cmd[10] =  snF;                       /* byte10 = multi-motor sync flag (0=off, 1=on) */
    cmd[11] =  raF;                       /* byte11 = rel/abs flag (0=rel, 1=abs) */
    cmd[12] =  0x6B;                      // 校验字节

    // 发送命令
    Motor_Send(cmd, 13);
}
/**
  * @brief    设置快速位置模式的运动参数
  * @param    addr：电机地址
  * @param    vel ：速度(RPM)   ，范围0 - 5000RPM
  * @param    acc ：加速度      ，范围0 - 255，注意：0是直接启动
  * @param    raF ：运动标志，0为相对上一输入目标位置进行相对位置运动，1为绝对值运动，2相对当前电机实时位置进行相对位置运动
  * @param    snF ：多机同步标志 ，false为不启用，true为启用
  * @retval   地址 + 功能码 + 命令状态 + 校验字节
  */
void Emm_V5_Set_QPos_Params(uint8_t addr, uint16_t vel, uint8_t acc, uint8_t raF, bool snF)
{
    __IO static uint8_t cmd[16] = {0};

    // 装载命令
    cmd[0]  =  addr;                      // 地址
    cmd[1]  =  0xF1;                      // 功能码
    cmd[2]  =  (uint8_t)(vel >> 8);       // 速度(RPM)高8位字节
    cmd[3]  =  (uint8_t)(vel >> 0);       // 速度(RPM)低8位字节
    cmd[4]  =  acc;                       // 加速度，注意：0是直接启动
    cmd[5] =  raF;                        // 相位/绝对标志，false为相对运动，true为绝对值运动
    cmd[6] =  snF;                        // 多机同步运动标志，false为不启用，true为启用
    cmd[7] =  0x6B;                       // 校验字节

    // 发送命令
    Motor_Send(cmd, 8);
}
/**
  * @brief    快速位置模式
  * @param    addr：电机地址
  * @param    clk ：脉冲数（带符号），默认16细分下+3200个脉冲电机转一圈，给-3200就反方向转一圈
  * @retval   地址 + 功能码 + 命令状态 + 校验字节
  */
void Emm_V5_QPos_Control(uint8_t addr, int32_t clk)
{
    __IO static uint8_t cmd[16] = {0};

    // 装载命令
    cmd[0]  =  addr;                      // 地址
    cmd[1]  =  0xFC;                      // 功能码
    cmd[2]  =  (uint8_t)(clk >> 24);      // 脉冲数(bit24 - bit31)
    cmd[3]  =  (uint8_t)(clk >> 16);      // 脉冲数(bit16 - bit23)
    cmd[4]  =  (uint8_t)(clk >> 8);       // 脉冲数(bit8  - bit15)
    cmd[5]  =  (uint8_t)(clk >> 0);       // 脉冲数(bit0  - bit7 )
    cmd[6] =  0x6B;                       // 校验字节

    // 发送命令
    Motor_Send(cmd, 7);
}
/**
  * @brief    立即停止
  * @param    addr  ：电机地址
  * @param    snF   ：多机同步标志，false为不启用，true为启用
  * @retval   地址 + 功能码 + 命令状态 + 校验字节
  */
void Emm_V5_Stop_Now(uint8_t addr, bool snF)
{
    __IO static uint8_t cmd[16] = {0};

    // 装载命令
    cmd[0] =  addr;                       // 地址
    cmd[1] =  0xFE;                       // 功能码
    cmd[2] =  0x98;                       // 辅助码
    cmd[3] =  snF;                        // 多机同步运动标志
    cmd[4] =  0x6B;                       // 校验字节

    // 发送命令
    Motor_Send(cmd, 5);
}
/**
  * @brief    多机同步运动
  * @param    addr  ：电机地址
  * @retval   地址 + 功能码 + 命令状态 + 校验字节
  */
void Emm_V5_Synchronous_motion(uint8_t addr)
{
    __IO static uint8_t cmd[16] = {0};

    // 装载命令
    cmd[0] =  addr;                       // 地址
    cmd[1] =  0xFF;                       // 功能码
    cmd[2] =  0x66;                       // 辅助码
    cmd[3] =  0x6B;                       // 校验字节

    // 发送命令
    Motor_Send(cmd, 4);
}
/**********************************************************
*** 原点回零命令
**********************************************************/
/**
  * @brief    设置单圈回零的零点位置
  * @param    addr  ：电机地址
  * @param    svF   ：是否存储标志，false为不存储，true为存储
  * @retval   地址 + 功能码 + 命令状态 + 校验字节
  */
void Emm_V5_Origin_Set_O(uint8_t addr, bool svF)
{
    __IO static uint8_t cmd[16] = {0};

    // 装载命令
    cmd[0] =  addr;                       // 地址
    cmd[1] =  0x93;                       // 功能码
    cmd[2] =  0x88;                       // 辅助码
    cmd[3] =  svF;                        // 是否存储标志，false为不存储，true为存储
    cmd[4] =  0x6B;                       // 校验字节

    // 发送命令
    Motor_Send(cmd, 5);
}
/**
  * @brief    触发回零
  * @param    addr   ：电机地址
  * @param    o_mode ：回零模式，0为单圈就近回零，1为单圈方向回零，2为多圈无限位碰撞回零，3为多圈有限位开关回零
  * @param    snF   ：多机同步标志，false为不启用，true为启用
  * @retval   地址 + 功能码 + 命令状态 + 校验字节
  */
void Emm_V5_Origin_Trigger_Return(uint8_t addr, uint8_t o_mode, bool snF)
{
    __IO static uint8_t cmd[16] = {0};

    // 装载命令
    cmd[0] =  addr;                       // 地址
    cmd[1] =  0x9A;                       // 功能码
    cmd[2] =  o_mode;                     // 回零模式，0为单圈就近回零，1为单圈方向回零，2为多圈无限位碰撞回零，3为多圈有限位开关回零
    cmd[3] =  snF;                        // 多机同步运动标志，false为不启用，true为启用
    cmd[4] =  0x6B;                       // 校验字节

    // 发送命令
    Motor_Send(cmd, 5);
}
/**
  * @brief    强制中断并退出回零
  * @param    addr  ：电机地址
  * @retval   地址 + 功能码 + 命令状态 + 校验字节
  */
void Emm_V5_Origin_Interrupt(uint8_t addr)
{
    __IO static uint8_t cmd[16] = {0};

    // 装载命令
    cmd[0] =  addr;                       // 地址
    cmd[1] =  0x9C;                       // 功能码
    cmd[2] =  0x48;                       // 辅助码
    cmd[3] =  0x6B;                       // 校验字节

    // 发送命令
    Motor_Send(cmd, 4);
}
/**
  * @brief    读取回零参数
  * @param    addr     ：电机地址
  * @retval   地址 + 功能码 + 命令状态 + 校验字节
  */
void Emm_V5_Origin_Read_Params(uint8_t addr)
{
    __IO static uint8_t cmd[16] = {0};

    // 装载命令
    cmd[0] =  addr;                       // 地址
    cmd[1] =  0x22;                       // 功能码
    cmd[2] =  0x6B;                       // 校验字节

    // 发送命令
    Motor_Send(cmd, 3);
}
/**
  * @brief    修改回零参数
  * @param    addr  ：电机地址
  * @param    svF   ：是否存储标志，false为不存储，true为存储
  * @param    o_mode ：回零模式，0为单圈就近回零，1为单圈方向回零，2为多圈无限位碰撞回零，3为多圈有限位开关回零
  * @param    o_dir  ：回零方向，0为CW，其余值为CCW
  * @param    o_vel  ：回零速度，单位：RPM（转/分钟）
  * @param    o_tm   ：回零超时时间，单位：毫秒
  * @param    sl_vel ：无限位碰撞回零检测转速，单位：RPM（转/分钟）
  * @param    sl_ma  ：无限位碰撞回零检测电流，单位：Ma（毫安）
  * @param    sl_ms  ：无限位碰撞回零检测时间，单位：Ms（毫秒）
  * @param    potF   ：上电自动触发回零，false为不使能，true为使能
  * @retval   地址 + 功能码 + 命令状态 + 校验字节
  */
void Emm_V5_Origin_Modify_Params(uint8_t addr, bool svF, uint8_t o_mode, uint8_t o_dir, uint16_t o_vel, uint32_t o_tm, uint16_t sl_vel, uint16_t sl_ma, uint16_t sl_ms, bool potF)
{
  __IO static uint8_t cmd[32] = {0};

  // 装载命令
  cmd[0] =  addr;                       // 地址
  cmd[1] =  0x4C;                       // 功能码
  cmd[2] =  0xAE;                       // 辅助码
  cmd[3] =  svF;                        // 是否存储标志，false为不存储，true为存储
  cmd[4] =  o_mode;                     // 回零模式，0为单圈就近回零，1为单圈方向回零，2为多圈无限位碰撞回零，3为多圈有限位开关回零
  cmd[5] =  o_dir;                      // 回零方向
  cmd[6]  =  (uint8_t)(o_vel >> 8);     // 回零速度(RPM)高8位字节
  cmd[7]  =  (uint8_t)(o_vel >> 0);     // 回零速度(RPM)低8位字节
  cmd[8]  =  (uint8_t)(o_tm >> 24);     // 回零超时时间(bit24 - bit31)
  cmd[9]  =  (uint8_t)(o_tm >> 16);     // 回零超时时间(bit16 - bit23)
  cmd[10] =  (uint8_t)(o_tm >> 8);      // 回零超时时间(bit8  - bit15)
  cmd[11] =  (uint8_t)(o_tm >> 0);      // 回零超时时间(bit0  - bit7 )
  cmd[12] =  (uint8_t)(sl_vel >> 8);    // 无限位碰撞回零检测转速(RPM)高8位字节
  cmd[13] =  (uint8_t)(sl_vel >> 0);    // 无限位碰撞回零检测转速(RPM)低8位字节
  cmd[14] =  (uint8_t)(sl_ma >> 8);     // 无限位碰撞回零检测电流(Ma)高8位字节
  cmd[15] =  (uint8_t)(sl_ma >> 0);     // 无限位碰撞回零检测电流(Ma)低8位字节
  cmd[16] =  (uint8_t)(sl_ms >> 8);     // 无限位碰撞回零检测时间(Ms)高8位字节
  cmd[17] =  (uint8_t)(sl_ms >> 0);     // 无限位碰撞回零检测时间(Ms)低8位字节
  cmd[18] =  potF;                      // 上电自动触发回零，false为不使能，true为使能
  cmd[19] =  0x6B;                      // 校验字节

  // 发送命令
    Motor_Send(cmd, 20);
}
/**
  * @brief    读取系统参数
  * @param    addr  ：电机地址
  * @param    s     ：系统参数类型
  * @retval   地址 + 功能码 + 命令状态 + 校验字节
  */
void Emm_V5_Read_Sys_Params(uint8_t addr, SysParams_t s)
{
    uint8_t i = 0; __IO static uint8_t cmd[16] = {0};

    // 装载命令
    cmd[i] = addr; ++i;                   // 地址

    switch(s)                             // 功能码
    {
    case S_VBUS : cmd[i] = 0x24; ++i; break;	// 读取总线电压
    case S_CBUS : cmd[i] = 0x26; ++i; break;	// 读取总线电流
    case S_CPHA : cmd[i] = 0x27; ++i; break;	// 读取相电流
    case S_ENCO : cmd[i] = 0x29; ++i; break;	// 读取编码器原始值
    case S_CLKC : cmd[i] = 0x30; ++i; break;	// 读取实时脉冲数
    case S_ENCL : cmd[i] = 0x31; ++i; break;	// 读取经过线性化校准后的编码器值
    case S_CLKI : cmd[i] = 0x32; ++i; break;	// 读取输入脉冲数
    case S_TPOS : cmd[i] = 0x33; ++i; break;	// 读取电机目标位置
    case S_SPOS : cmd[i] = 0x34; ++i; break;	// 读取电机实时设定的目标位置
    case S_VEL  : cmd[i] = 0x35; ++i; break;	// 读取电机实时转速
    case S_CPOS : cmd[i] = 0x36; ++i; break;	// 读取电机实时位置
    case S_PERR : cmd[i] = 0x37; ++i; break;	// 读取电机位置误差
    case S_VBAT : cmd[i] = 0x38; ++i; break;	// 读取多圈编码器电池电压（Y42）
    case S_TEMP : cmd[i] = 0x39; ++i; break;	// 读取电机实时温度（Y42）
    case S_FLAG : cmd[i] = 0x3A; ++i; break;	// 读取电机状态标志位
    case S_OFLAG: cmd[i] = 0x3B; ++i; break;	// 读取回零状态标志位
    case S_OAF  : cmd[i] = 0x3C; ++i; break;	// 读取电机状态标志位 + 回零状态标志位（Y42）
    case S_PIN  : cmd[i] = 0x3D; ++i; break;	// 读取引脚状态（Y42）
    default: break;
    }

    cmd[i] = 0x6B; ++i;                   // 校验字节

    // 发送命令
    Motor_Send(cmd, i);
}
/**********************************************************
*** 读写驱动参数命令
**********************************************************/
/**
  * @brief    修改电机ID地址
  * @param    addr     ：电机地址
  * @param    svF      ：是否存储标志，false为不存储，true为存储
  * @param    id			 ：默认电机ID为1，可修改为1-255，0为广播地址
  * @retval   地址 + 功能码 + 命令状态 + 校验字节
  */
void Emm_V5_Modify_Motor_ID(uint8_t addr, bool svF, uint8_t id)
{
    __IO static uint8_t cmd[16] = {0};

    // 装载命令
    cmd[0] =  addr;                       // 地址
    cmd[1] =  0xAE;                       // 功能码
    cmd[2] =  0x4B;                       // 辅助码
    cmd[3] =  svF;                        // 是否存储标志，false为不存储，true为存储
    cmd[4] =  id;                  				// 默认电机ID为1，可修改为1-255，0为广播地址
    cmd[5] =  0x6B;                       // 校验字节

    // 发送命令
    Motor_Send(cmd, 6);
}
/**
  * @brief    修改细分值
  * @param    addr     ：电机地址
  * @param    svF      ：是否存储标志，false为不存储，true为存储
  * @param    mstep		 ：默认细分为16，可修改为1-2556，0为256细分
  * @retval   地址 + 功能码 + 命令状态 + 校验字节
  */
void Emm_V5_Modify_MicroStep(uint8_t addr, bool svF, uint8_t mstep)
{
    __IO static uint8_t cmd[16] = {0};

    // 装载命令
    cmd[0] =  addr;                       // 地址
    cmd[1] =  0x84;                       // 功能码
    cmd[2] =  0x8A;                       // 辅助码
    cmd[3] =  svF;                        // 是否存储标志，false为不存储，true为存储
    cmd[4] =  mstep;                 	 		// 默认细分为16，可修改为1-2556，0为256细分
    cmd[5] =  0x6B;                       // 校验字节

    // 发送命令
    Motor_Send(cmd, 6);
}
/**
  * @brief    修改掉电标志
  * @param    addr     ：电机地址
  * @param    pdf		 	 ：掉电标志
  * @retval   地址 + 功能码 + 命令状态 + 校验字节
  */
void Emm_V5_Modify_PDFlag(uint8_t addr, bool pdf)
{
    __IO static uint8_t cmd[16] = {0};

    // 装载命令
    cmd[0] =  addr;                       // 地址
    cmd[1] =  0x50;                       // 功能码
    cmd[2] =  pdf;                 	 			// 掉电标志
    cmd[3] =  0x6B;                       // 校验字节

    // 发送命令
    Motor_Send(cmd, 4);
}
/**
  * @brief    修改开环模式工作电流
  * @param    addr     ：电机地址
  * @param    svF      ：是否存储标志，false为不存储，true为存储
  * @param    om_ma 	 ：开环模式工作电流，单位mA
  * @retval   地址 + 功能码 + 命令状态 + 校验字节
  */
void Emm_V5_Modify_OM_mA(uint8_t addr, bool svF, uint16_t om_ma)
{
    __IO static uint8_t cmd[16] = {0};

    // 装载命令
    cmd[0] =  addr;                       // 地址
    cmd[1] =  0x44;                       // 功能码
    cmd[2] =  0x33;                       // 辅助码
    cmd[3] =  svF;                        // 是否存储标志，false为不存储，true为存储
    cmd[4] =  (uint8_t)(om_ma >> 8);			// 开环模式工作电流，单位mA
    cmd[5] =  (uint8_t)(om_ma >> 0);
    cmd[6] =  0x6B;                       // 校验字节

    // 发送命令
    Motor_Send(cmd, 7);
}
/**
  * @brief    修改闭环模式最大电流
  * @param    addr     ：电机地址
  * @param    svF      ：是否存储标志，false为不存储，true为存储
  * @param    foc_mA 	 ：闭环模式最大电流，单位mA
  * @retval   地址 + 功能码 + 命令状态 + 校验字节
  */
void Emm_V5_Modify_FOC_mA(uint8_t addr, bool svF, uint16_t foc_mA)
{
    __IO static uint8_t cmd[16] = {0};

    // 装载命令
    cmd[0] =  addr;                       // 地址
    cmd[1] =  0x45;                       // 功能码
    cmd[2] =  0x66;                       // 辅助码
    cmd[3] =  svF;                        // 是否存储标志，false为不存储，true为存储
    cmd[4] =  (uint8_t)(foc_mA >> 8);			// 闭环模式最大电流，单位mA
    cmd[5] =  (uint8_t)(foc_mA >> 0);
    cmd[6] =  0x6B;                       // 校验字节

    // 发送命令
    Motor_Send(cmd, 7);
}
/**
  * @brief    读取PID参数
  * @param    addr     ：电机地址
  * @retval   地址 + 功能码 + 命令状态 + 校验字节
  */
void Emm_V5_Read_PID_Params(uint8_t addr)
{
    __IO static uint8_t cmd[16] = {0};

    // 装载命令
    cmd[0] =  addr;                       // 地址
    cmd[1] =  0x21;                       // 功能码
    cmd[2] =  0x6B;                       // 校验字节

    // 发送命令
    Motor_Send(cmd, 3);
}
/**
  * @brief    修改PID参数
  * @param    addr     ：电机地址
  * @param    svF      ：是否存储标志，false为不存储，true为存储
  * @param    kp 	 		 ：比例系数，默认为Y42/18000
    * @param    ki 	 		 ：积分系数，默认为Y42/10
    * @param    kd 	 		 ：微分系数，默认为Y42/18000
  * @retval   地址 + 功能码 + 命令状态 + 校验字节
  */
void Emm_V5_Modify_PID_Params(uint8_t addr, bool svF, uint32_t kp, uint32_t ki, uint32_t kd)
{
    __IO static uint8_t cmd[20] = {0};

    // 装载命令
    cmd[0]  =  addr;                      // 地址
    cmd[1]  =  0x4A;                      // 功能码
    cmd[2]  =  0xC3;                      // 辅助码
    cmd[3]  =  svF;                       // 是否存储标志，false为不存储，true为存储
    cmd[4]  =  (uint8_t)(kp >> 24);				// kp
    cmd[5]  =  (uint8_t)(kp >> 16);
    cmd[6]  =  (uint8_t)(kp >> 8);
    cmd[7]  =  (uint8_t)(kp >> 0);
    cmd[8]  =  (uint8_t)(ki >> 24);				// ki
    cmd[9]  =  (uint8_t)(ki >> 16);
    cmd[10] =  (uint8_t)(ki >> 8);
    cmd[11] =  (uint8_t)(ki >> 0);
    cmd[12] =  (uint8_t)(kd >> 24);				// kd
    cmd[13] =  (uint8_t)(kd >> 16);
    cmd[14] =  (uint8_t)(kd >> 8);
    cmd[15] =  (uint8_t)(kd >> 0);
    cmd[16] =  0x6B;                      // 校验字节

    // 发送命令
    Motor_Send(cmd, 17);
}
/**********************************************************
*** 读取所有驱动参数命令
**********************************************************/
/**
  * @brief    读取系统状态参数
  * @param    addr     ：电机地址
  * @retval   地址 + 功能码 + 命令状态 + 校验字节
  */
void Emm_V5_Read_System_State_Params(uint8_t addr)
{
    __IO static uint8_t cmd[16] = {0};

    // 装载命令
    cmd[0] =  addr;                       // 地址
    cmd[1] =  0x43;                       // 功能码
    cmd[2] =  0x7A;                       // 辅助码
    cmd[3] =  0x6B;                       // 校验字节

    // 发送命令
    Motor_Send(cmd, 4);
}
/**
  * @brief    读取驱动配置参数
  * @param    addr     ：电机地址
  * @retval   地址 + 功能码 + 命令状态 + 校验字节
  */
void Emm_V5_Read_Motor_Conf_Params(uint8_t addr)
{
    __IO static uint8_t cmd[16] = {0};

    // 装载命令
    cmd[0] =  addr;                       // 地址
    cmd[1] =  0x42;                       // 功能码
    cmd[2] =  0x6C;                       // 辅助码
    cmd[3] =  0x6B;                       // 校验字节

    // 发送命令
    Motor_Send(cmd, 4);
}