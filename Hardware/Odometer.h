#ifndef __ODOMETER_H
#define __ODOMETER_H

/*
 * =====================================================================
 * Odometer —— 里程计 (双轮平均 + 单轮兜底)
 * ---------------------------------------------------------------------
 * 所属层次 : 感知
 * 调用节拍 : 5ms (main 控制拍中调用一次)
 * 输入     : Encoder 左右累计计数
 * 输出     : 里程 mm · 标定点以来里程 · 车速 mm/s · 健康标志
 * 关键参数 : 轮周长 141mm · 812 counts/圈 · 默认标定系数 1000
 * 硬件依赖 : Encoder (TIM3/TIM4)
 * =====================================================================
 */

#include "stm32f10x.h"
#include "RobotSpec.h"

/* 轮周长, 单位 um; 默认取 RobotSpec 的 141000 */
#ifndef ODO_WHEEL_CIRC_UM
#define ODO_WHEEL_CIRC_UM       ROBOT_WHEEL_CIRC_UM
#endif

/* 单轮兜底: 一侧编码器失效时, 用仍在动的一侧 ×2 估算总里程 */
#ifndef ODO_SINGLE_WHEEL_FALLBACK
#define ODO_SINGLE_WHEEL_FALLBACK   1
#endif
/* 一侧连续静默超过该时间 (ms) 才认定它失效 */
#ifndef ODO_SINGLE_QUIET_MS
#define ODO_SINGLE_QUIET_MS         1000U
#endif
/* 单次采样增量达到该计数才认为该侧"还活着" */
#ifndef ODO_SINGLE_MIN_COUNTS
#define ODO_SINGLE_MIN_COUNTS       3
#endif

#include "Encoder.h"

void Odometer_Init(void);

/* 5ms 调一次: 采样编码器并更新里程 */
void Odometer_Update(void);

#define ODO_SCALE_DEFAULT   1000L

/* 里程标定系数: 实际 mm = 原始 mm × scale / 1000 */
int32_t  Odometer_GetScale(void);
void     Odometer_SetScale(int32_t scale);
void     Odometer_ResetScale(void);

/* 上电以来的总里程, mm */
int32_t Odometer_GetMm(void);

/* 双轮平均计数 (s_sumCounts/2) */
int32_t Odometer_GetCounts(void);

/* 记录当前里程为参照点 (之后用 SinceMm/SinceCounts 取差) */
void Odometer_Mark(void);

int32_t Odometer_SinceMm(void);

int32_t Odometer_SinceCounts(void);

/* 估算车速, mm/s (一阶滤波) */
int16_t Odometer_GetSpeedMmS(void);

/* 编码器健康 且 未长时间堵转 */
uint8_t Odometer_IsHealthy(void);

/* 上层告知当前是否在命令电机转动, 用于堵转判断 */
void Odometer_NotifyCommanded(int16_t leftSpeed, int16_t rightSpeed);

/* 单轮兜底状态: 0=双轮正常, 1=仅左轮有效, 2=仅右轮有效 */
uint8_t Odometer_GetSingleWheelMode(void);

void Odometer_Reset(void);

#endif
