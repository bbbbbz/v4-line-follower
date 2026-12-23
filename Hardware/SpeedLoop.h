#ifndef __SPEEDLOOP_H
#define __SPEEDLOOP_H

/*
 * =====================================================================
 * SpeedLoop —— 左右轮速度闭环(增量式 PI + 前馈)
 * ---------------------------------------------------------------------
 * 所属层次 : 执行控制(速度环)
 * 调用节拍 : SpeedLoop_Tick1ms() 每 1ms; 内部按 SL_PERIOD_MS(10ms) 执行
 * 输入     : 编码器 CNT(左 TIM4 / 右 TIM3); 目标速度(百分比 -100..100 或计数/10ms)
 * 输出     : Motor_SetPwmRaw(); 默认开启(SL_ENABLE_DEFAULT=1)
 * 关键参数 : 最大 PWM 240 · 周期 255 · Kp/Ki/Kd(x100) · 前馈偏置/增益
 * 硬件依赖 : 无(经 Encoder / Motor)
 * =====================================================================
 * 约定:
 *   - 速度与 PID 输出用 Q8 定点(×256)保存, 增益放大 100 倍, 全程无浮点。
 *   - 目标为 0 时强制输出 0; 增量式 PID 的 u 不会自己回到 0。
 *   - 本模块直接读硬件 CNT 做差分, 不调用 Encoder_Update(), 与里程层互不干扰。
 *   - side 参数: 0 = 左轮, 1 = 右轮。
 */

#include "stm32f10x.h"

/* 速度环执行周期(ms) */
#ifndef SL_PERIOD_MS
#define SL_PERIOD_MS            10U
#endif
/* 闭环持续输出 PWM 上限(0..255) */
#ifndef SL_MAX_PWM
#define SL_MAX_PWM              240
#endif
/* PWM 满量程, 必须等于 Motor 的 MOTOR_PWM_RAW_PERIOD */
#ifndef SL_PWM_PERIOD
#define SL_PWM_PERIOD           255
#endif
/* 百分比 -> 计数/10ms 的比例尺: 100% 对应多少计数 */
#ifndef SL_COUNTS_AT_100
#define SL_COUNTS_AT_100        82
#endif

/* PID 增益, 放大 100 倍 */
#ifndef SL_KP_X100
#define SL_KP_X100              200
#endif
#ifndef SL_KI_X100
#define SL_KI_X100              35
#endif
#ifndef SL_KD_X100
#define SL_KD_X100              0
#endif

/* 前馈: pwm = (SL_FF_BIAS_X100 + SL_FF_GAIN_X100 * |目标|) / 100 */
#ifndef SL_FF_ENABLE
#define SL_FF_ENABLE            1
#endif
#ifndef SL_FF_BIAS_X100
#define SL_FF_BIAS_X100         4000
#endif
#ifndef SL_FF_GAIN_X100
#define SL_FF_GAIN_X100         500
#endif

/* 起转最小 PWM: 非零目标时输出不低于该值(否则电机克服不了静摩擦) */
#ifndef SL_PWM_MIN_RUN
#define SL_PWM_MIN_RUN          30
#endif
/* 实际速度的平滑右移位数(1 表示取两次采样均值) */
#ifndef SL_ACT_SHIFT
#define SL_ACT_SHIFT            1U
#endif
/* 单拍编码器增量超过该值视为毛刺, 丢弃本拍采样 */
#ifndef SL_GLITCH_COUNTS
#define SL_GLITCH_COUNTS        120
#endif
/* 堵转判定的持续拍数 */
#ifndef SL_STALL_TICKS
#define SL_STALL_TICKS          150U
#endif

/* ----- 起步 kick(默认关闭, 阶梯补 PWM 帮助克服静摩擦) ----- */
#ifndef SL_KICK_EN
#define SL_KICK_EN              0
#endif
#ifndef SL_KICK_PWM
#define SL_KICK_PWM             150
#endif
#ifndef SL_KICK_PWM_MAX
#define SL_KICK_PWM_MAX         200
#endif
#ifndef SL_KICK_STEP
#define SL_KICK_STEP            8
#endif
#ifndef SL_KICK_ARM_TICKS
#define SL_KICK_ARM_TICKS       2
#endif
#ifndef SL_KICK_MIN_TARGET
#define SL_KICK_MIN_TARGET      6
#endif
#ifndef SL_KICK_RELEASE
#define SL_KICK_RELEASE         4
#endif
#ifndef SL_KICK_MAX_TICKS
#define SL_KICK_MAX_TICKS       40U
#endif
#ifndef SL_KICK_HANDOFF_PWM
#define SL_KICK_HANDOFF_PWM     165
#endif

/* 上电默认是否闭环: 1 = 闭环, 0 = 旁路(不碰电机) */
#ifndef SL_ENABLE_DEFAULT
#define SL_ENABLE_DEFAULT       1
#endif

#define SL_MODE_OFF             0U   /* 旁路: 不写电机 */
#define SL_MODE_CLOSED          1U   /* 闭环 */

/* ----- 生命周期与使能 ----- */
void    SpeedLoop_Init(void);
void    SpeedLoop_Tick1ms(void);
void    SpeedLoop_SetEnabled(uint8_t en);
uint8_t SpeedLoop_IsEnabled(void);
uint8_t SpeedLoop_GetMode(void);
uint8_t SpeedLoop_OwnsMotor(void);        /* 恒返回 0(历史兼容接口) */
void    SpeedLoop_Reset(void);            /* 清 PID 状态并按前馈预装 */
void    SpeedLoop_Hold(void);             /* 暂停输出并挂起 PID */
void    SpeedLoop_SuspendOutput(void);    /* 暂停输出, 保留 PID 状态 */

/* ----- 目标设定 ----- */
void SpeedLoop_SetTargetCounts(int16_t left, int16_t right);       /* 计数/10ms */
void SpeedLoop_SetTargetFromPercent(int16_t left, int16_t right);  /* -100..100 */

/* ----- 参数与状态查询 ----- */
void    SpeedLoop_SetGainsX100(int32_t kp, int32_t ki, int32_t kd);
int32_t SpeedLoop_GetKpX100(void);
int32_t SpeedLoop_GetKiX100(void);
int32_t SpeedLoop_GetKdX100(void);
void    SpeedLoop_SetFFScale(int16_t scale);   /* 前馈输出百分比缩放 0..200 */
int16_t SpeedLoop_GetFFScale(void);

int16_t SpeedLoop_GetTarget(uint8_t side);
int16_t SpeedLoop_GetActual(uint8_t side);
int16_t SpeedLoop_GetPwm(uint8_t side);
int16_t SpeedLoop_GetErr(uint8_t side);
uint8_t SpeedLoop_GetFault(void);              /* bit0 左堵转, bit1 右堵转 */
void    SpeedLoop_ReportLine(void);

/* ----- 单位换算 ----- */
int32_t SpeedLoop_CountsToMmS(int32_t counts);           /* 计数/10ms -> mm/s */
int32_t SpeedLoop_CountsToOutputRpmX10(int32_t counts);  /* -> 输出轴 rpm x10 */
int32_t SpeedLoop_CountsToMotorRpm(int32_t counts);      /* -> 电机轴 rpm */

#endif
