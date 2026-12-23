#ifndef __DRIVE_H
#define __DRIVE_H

/*
 * =====================================================================
 * Drive —— 差速混控 + 唯一上层电机出口
 * ---------------------------------------------------------------------
 * 所属层次 : 执行
 * 调用节拍 : 5ms (各控制模块调用)
 * 输入     : 左右轮速度 (-100..100)、弧线(基速+转向)、原地转
 * 输出     : 速度环目标 或 Motor_SetAll; 同时记录本拍驱动来源
 * 关键参数 : 2WD 仅后轮有效; 速度 -100..100
 * 硬件依赖 : Motor (TIM1 CH1/CH4)
 * =====================================================================
 */

#include "stm32f10x.h"
#include "Motor.h"

/* 左右轮对应的逻辑电机通道 (两驱只用后轮) */
#ifndef DRV_CH_LEFT
#define DRV_CH_LEFT     MOTOR_LEFT_REAR
#endif
#ifndef DRV_CH_RIGHT
#define DRV_CH_RIGHT    MOTOR_RIGHT_REAR
#endif

typedef char Drive_ChannelCheck[(DRV_CH_LEFT != DRV_CH_RIGHT) ? 1 : -1];

#define DRV_SPEED_MAX       ROBOT_SPEED_MAX
#define DRV_SPEED_MIN       (-DRV_SPEED_MAX)

#define DRV_MODE_STOP       0
#define DRV_MODE_WHEEL      1
#define DRV_MODE_PIVOT      2
#define DRV_MODE_BRAKE      3

/* 驱动来源标记, 用于日志 ctl= 字段追踪本拍谁在写电机 */
#define DRV_SRC_NONE      0U
#define DRV_SRC_STOP      1U
#define DRV_SRC_PID       2U
#define DRV_SRC_LAGATE    3U
#define DRV_SRC_DASH      4U
#define DRV_SRC_TCPREADV  5U
#define DRV_SRC_TCTURN    6U
#define DRV_SRC_TCBRAKE   7U
#define DRV_SRC_SL        8U

void Drive_Init(void);

/* 设置左右轮速度; 速度环开启时转成目标计数交给 SpeedLoop */
void Drive_SetWheel(int16_t left, int16_t right);

/* 差速弧线: 左=base+steer, 右=base-steer, 自动限幅 */
void Drive_Arc(float base, float steer);

/* 原地转向: dir>0 右转 (左正右负), dir<0 左转, dir=0 停车 */
void Drive_Pivot(int8_t dir, int16_t magnitude);

/* 滑行停车 (清 SpeedLoop 目标, 两路 PWM=0) */
void Drive_Stop(void);

/* 刹车 (两路方向脚全高 + 满占空比); 不经过 SpeedLoop */
void Drive_Brake(void);

int16_t Drive_GetLeft(void);
int16_t Drive_GetRight(void);

uint8_t Drive_GetMode(void);

/* 每控制拍开头清驱动来源标记 */
void        Drive_BeginTick(void);
void        Drive_NoteSource(uint8_t src);
uint8_t     Drive_GetSource(void);
const char *Drive_GetSourceStr(void);

#endif
