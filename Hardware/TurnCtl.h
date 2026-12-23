#ifndef __TURNCTL_H
#define __TURNCTL_H

/*
 * =====================================================================
 * TurnCtl —— 转弯控制(触发后预进 -> 陀螺闭环转向 -> 刹车 -> 精修 -> 交还)
 * ---------------------------------------------------------------------
 * 所属层次 : 执行控制(转弯)
 * 调用节拍 : TurnCtl_Task() 每个控制拍(5ms)调用; 内部 10ms 执行一次控制
 * 输入     : 目标角度(0.1°, 正 = 右转)、触发类型、陀螺航向/角速度、编码器
 * 输出     : Motor_Set(左右, 百分比); 完成后调用 RoutePlan_Advance()
 * 关键参数 : 预进 99/106(45°)/83(丢线) mm · 角速度 68/197 dps · 刹车阈值动态估算
 * 硬件依赖 : Imu, Encoder, Motor, LineSensor(丢线等待)
 * =====================================================================
 * 转弯流程:
 *   1. Request(角度, 触发类型):
 *        类型 POINT          -> 直接进转向(phase=3)
 *        类型 RIGHT90/DIAG45/TRAPEZOID -> 按里程预进(phase=1)
 *        其他(丢线)          -> 先直行等真丢线, 再按里程预进(phase=2)
 *   2. 预进(phase=1/2): 低速直行到 advTarget(表内转角段可叠加 advAddMm)
 *   3. 转向(phase=3): 每 10ms 一次
 *        - 按剩余角度选择目标角速度(加速/减速/慢爬), 斜率限幅
 *        - 角速度 PI 控制(带前馈 + 死区补偿), 左右轮差速
 *        - 剩余角度 <= 刹车阈值(按当前角速度预测滑行角) -> 刹车
 *   4. 刹车: 两轮抱死滑行, 陀螺/轮速确认停稳; 误差 > 1.5° 且精修次数 <2 -> CREEP 再修
 *   5. DONE: 停电机, RoutePlan_Advance(), 释放电机所有权
 *   超时 / 堵转 -> ABORT, 停电机。
 */

#include "stm32f10x.h"

/* ----- 预进距离与限时 ----- */
#ifndef TURN_PRE_ADV_MM
#define TURN_PRE_ADV_MM         99     /* 触发后预进距离(mm), 一般转弯 */
#endif
#ifndef TURN_DIAG45_ADV_MM
#define TURN_DIAG45_ADV_MM      106    /* 45° 灯型触发后的预进距离(mm) */
#endif
#ifndef TURN_LOST_ADV_MM
#define TURN_LOST_ADV_MM        83     /* 丢线触发后(从丢线点起)的预进距离(mm) */
#endif
#ifndef TURN_PRE_ADV_TIMEOUT_MS
#define TURN_PRE_ADV_TIMEOUT_MS 1500U  /* 预进超时, 超时直接进转向 */
#endif
#ifndef TURN_PRE_ADV_MAX_MM
#define TURN_PRE_ADV_MAX_MM     200    /* 等丢线阶段的最大直行距离(mm) */
#endif

/* 预进末段减速(TAPER): 剩余 <= TAPER_MM 时降到 TAPER_SPEED(百分比) */
#ifndef TURN_PREADV_TAPER_EN
#define TURN_PREADV_TAPER_EN    1
#endif
#ifndef TURN_PREADV_TAPER_MM
#define TURN_PREADV_TAPER_MM    60
#endif
#ifndef TURN_PREADV_TAPER_SPEED
#define TURN_PREADV_TAPER_SPEED 18
#endif

/* ----- 底盘几何(换算用) ----- */
#ifndef PT_TRACK_WIDTH_MM
#define PT_TRACK_WIDTH_MM       152.0f
#endif
#ifndef PT_WHEEL_CIRC_MM
#define PT_WHEEL_CIRC_MM        141.0f
#endif
#ifndef PT_COUNTS_PER_REV
#define PT_COUNTS_PER_REV       812.0f
#endif
#define PT_MM_PER_COUNT         (PT_WHEEL_CIRC_MM / PT_COUNTS_PER_REV)

/* ----- 节拍 ----- */
#ifndef PT_PERIOD_MS
#define PT_PERIOD_MS            10U
#endif
#define PT_DT_S                 ((float)PT_PERIOD_MS / 1000.0f)
#ifndef PT_REPORT_MS
#define PT_REPORT_MS            50U
#endif

/* ----- 目标角速度分段(按剩余角度) ----- */
#ifndef PT_ERR_FAST_DEG
#define PT_ERR_FAST_DEG         35.0f
#endif
#ifndef PT_ERR_SLOW_DEG
#define PT_ERR_SLOW_DEG         12.0f
#endif

/* ----- 刹车与滑行预测 ----- */
#ifndef PT_BRAKE_BASE_DEG
#define PT_BRAKE_BASE_DEG       1.0f   /* 刹车基础阈值(°) */
#endif
#ifndef PT_BRAKE_DECEL_DPS2
#define PT_BRAKE_DECEL_DPS2     850.0f /* 默认减速度估计(°/s^2) */
#endif
#ifndef PT_BRAKE_PRED_A_FACTOR
#define PT_BRAKE_PRED_A_FACTOR  0.85f  /* 预测滑行角系数(安全余量) */
#endif
#ifndef PT_BRAKE_COAST_MAX_DEG
#define PT_BRAKE_COAST_MAX_DEG  60.0f  /* 滑行角预测上限(°) */
#endif
#ifndef PT_BRAKE_STOP_GYRO_LSB
#define PT_BRAKE_STOP_GYRO_LSB  100    /* 陀螺停稳阈值(LSB) */
#endif
#ifndef PT_BRAKE_STILL_CONFIRM
#define PT_BRAKE_STILL_CONFIRM  2U     /* 连续停稳确认次数 */
#endif
#ifndef PT_FINE_TRIM_MAX_DEG
#define PT_FINE_TRIM_MAX_DEG    12.0f  /* 误差超过该值且未超时: 继续等停稳 */
#endif
#ifndef PT_FINE_TRIM_DEG
#define PT_FINE_TRIM_DEG        1.5f   /* 误差超过该值: 进入精修(CREEP) */
#endif
#ifndef PT_BRAKE_STOP_DPS
#define PT_BRAKE_STOP_DPS       8.0f   /* 陀螺不可用时用轮速判停稳(°/s) */
#endif
#ifndef PT_BRAKE_MAX_MS
#define PT_BRAKE_MAX_MS         500U   /* 刹车阶段最长时间 */
#endif

/* 减速度在线学习(用每次刹车的实际滑行角反推) */
#ifndef PT_BRAKE_A_LEARN_EN
#define PT_BRAKE_A_LEARN_EN     1
#endif
#ifndef PT_BRAKE_A_MIN
#define PT_BRAKE_A_MIN          450.0f
#endif
#ifndef PT_BRAKE_A_MAX
#define PT_BRAKE_A_MAX          2400.0f
#endif
#ifndef PT_BRAKE_A_EMA
#define PT_BRAKE_A_EMA          0.35f
#endif

/* ----- 转角速度输出 ----- */
#ifndef PT_OMEGA_FINE_DPS
#define PT_OMEGA_FINE_DPS       33.0f  /* 精修/二次转向时的角速度上限 */
#endif
#ifndef PT_OMEGA_MAX_DPS
#define PT_OMEGA_MAX_DPS        197.0f
#endif
#ifndef PT_OMEGA_SLOW_DPS
#define PT_OMEGA_SLOW_DPS       68.0f
#endif
#ifndef PT_OMEGA_CREEP_DPS
#define PT_OMEGA_CREEP_DPS      68.0f
#endif
#ifndef PT_OMEGA_SLEW_DPS_S
#define PT_OMEGA_SLEW_DPS_S     2400.0f /* 角速度斜率(°/s^2) */
#endif
#ifndef PT_ACCEL_KICK_DPS
#define PT_ACCEL_KICK_DPS       100.0f  /* 起步角速度初值 */
#endif

/* ----- 轮速 PI + 前馈 ----- */
#ifndef PT_VEL_KP
#define PT_VEL_KP               0.100f
#endif
#ifndef PT_VEL_KI
#define PT_VEL_KI               0.250f
#endif
#ifndef PT_VEL_I_LIMIT
#define PT_VEL_I_LIMIT          40.0f
#endif
#ifndef PT_PI_LIMIT
#define PT_PI_LIMIT             45.0f
#endif
#ifndef PT_PI_LIMIT_NEG
#define PT_PI_LIMIT_NEG         (-70.0f)
#endif
#ifndef PT_PWM_MAX
#define PT_PWM_MAX              100.0f
#endif
#ifndef PT_PWM_DEADBAND
#define PT_PWM_DEADBAND         42.0f   /* 死区补偿(百分比) */
#endif
#ifndef PT_VEL_FF_GAIN
#define PT_VEL_FF_GAIN          0.045f
#endif

/* 单次转弯总超时 */
#ifndef PT_ROUTE_TIMEOUT_MS
#define PT_ROUTE_TIMEOUT_MS     4000U
#endif

typedef struct {
    float kp;
    float ki;
    float kd;
    float integral;
    float prevErr;
    float outMin;
    float outMax;
} TC_PID_t;

typedef enum {
    TC_IDLE    = 0,
    TC_ACCEL   = 1,
    TC_DECEL   = 2,
    TC_CREEP   = 3,
    TC_BRAKE   = 4,
    TC_DONE    = 5,
    TC_ABORT   = 6,
    TC_PREADV  = 7
} TC_State_t;

void     TurnCtl_Init(void);
uint8_t  TurnCtl_Request(int32_t angleX10, uint8_t trigType); /* 1=已接受 */
void     TurnCtl_Task(void);
uint8_t  TurnCtl_OwnsMotor(void);    /* 转弯/预进期间为 1, 其他模块应让路 */

uint8_t  TurnCtl_IsTurning(void);    /* 1=正在转向(phase 3) */
uint8_t  TurnCtl_IsDone(void);
int32_t  TurnCtl_GetRemainX10(void);
uint8_t  TurnCtl_GetPhase(void);     /* 0 空闲 1 预进 2 等丢线预进 3 转向 */
void     TurnCtl_Abort(void);

uint8_t  TurnCtl_GetState(void);
int32_t  TurnCtl_GetOmegaDesX10(void); /* 目标角速度 x10 dps */
int32_t  TurnCtl_GetOmegaActX10(void); /* 实际角速度 x10 dps */
uint8_t  TurnCtl_GetFinePass(void);    /* 已精修次数 */

#endif
