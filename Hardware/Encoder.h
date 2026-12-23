#ifndef __ENCODER_H
#define __ENCODER_H

/*
 * =====================================================================
 * Encoder —— 左右正交编码器测速与健康检测
 * ---------------------------------------------------------------------
 * 所属层次 : 感知
 * 调用节拍 : 5ms (由 Odometer_Update 内部调用)
 * 输入     : TIM3 / TIM4 正交编码器计数
 * 输出     : 本周期间增量 delta · 累计 total · 毛刺与健康标志
 * 关键参数 : 7 脉冲/电机转 × 29 减速比 × 4 倍频 = 812 counts/输出圈
 * 硬件依赖 : 左 TIM4 PB6/PB7 (反向) · 右 TIM3 PA6/PA7 (正向)
 * =====================================================================
 */

#include "stm32f10x.h"
#include "BoardPins.h"
#include "RobotSpec.h"

#ifndef ENC_PULSES_PER_MOTOR_REV
#define ENC_PULSES_PER_MOTOR_REV    ROBOT_ENC_PULSES_PER_REV
#endif
#ifndef ENC_GEAR_RATIO
#define ENC_GEAR_RATIO              ROBOT_ENC_GEAR_RATIO
#endif

/* 输出轴转一圈的计数 = 7 × 29 × 4 = 812 */
#define ENC_COUNTS_PER_OUTPUT_REV   (ENC_PULSES_PER_MOTOR_REV * ENC_GEAR_RATIO * 4)

/* 安装方向补偿: 左轮反转接线, 右轮正接 */
#ifndef ENC_LEFT_INVERT
#define ENC_LEFT_INVERT             1
#endif
#ifndef ENC_RIGHT_INVERT
#define ENC_RIGHT_INVERT            0
#endif

#define ENC_LEFT                    0
#define ENC_RIGHT                   1

void Encoder_Init(void);

/* 仅在需要重映射时配置 AFIO; 当前默认脚不调用 */
void Encoder_ConfigRemap(void);

/* 采样一次两路计数 (5ms 调一次), 更新 delta/total/健康状态 */
void Encoder_Update(void);

/* 返回最近一次 5ms 增量 (已做方向修正与毛刺剔除) */
int16_t Encoder_GetDelta(uint8_t side);

/* 返回累计计数 (带符号, 方向已修正) */
int32_t Encoder_GetTotal(uint8_t side);

/* 直接读定时器当前计数值, 供速度环 10ms 采样 */
uint16_t Encoder_ReadRawCount(uint8_t side);

/* 清零增量与累计, 并把 lastCnt 对齐到当前计数 */
void Encoder_Reset(void);

/* 最近 20 个周期是否无毛刺 */
uint8_t Encoder_IsHealthy(void);

uint16_t Encoder_GetGlitchCount(void);

#endif
