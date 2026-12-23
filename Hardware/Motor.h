#ifndef __MOTOR_H
#define __MOTOR_H

/*
 * =====================================================================
 * Motor —— TB6612 两路直流电机底层驱动
 * ---------------------------------------------------------------------
 * 所属层次 : 执行 (最底层, 唯一直接写 PWM 定时器的模块)
 * 调用节拍 : 按需 (速度环 10ms / 转弯 5ms / 台架命令)
 * 输入     : 左/右轮目标百分比 (-100..100) 或 raw PWM (-240..240)
 * 输出     : TIM1 CH1 (PA8, 右轮) / CH4 (PA11, 左轮) PWM
 * 关键参数 : PWM 12kHz · 满量程 255 · 有效上限 240 · 速度量纲 -100..100
 * 硬件依赖 : TIM1 CH1=PA8 右 · CH4=PA11 左 · 左方向 PB12/PB13 · 右方向 PB15/PB14
 * =====================================================================
 */

#include "stm32f10x.h"
#include "RobotSpec.h"

/* 逻辑电机编号: 本车两驱, 只用 LEFT_REAR / RIGHT_REAR */
#define MOTOR_LEFT_FRONT    0
#define MOTOR_LEFT_REAR     1
#define MOTOR_RIGHT_FRONT   2
#define MOTOR_RIGHT_REAR    3

#define MOTOR_SPEED_MAX     ROBOT_SPEED_MAX
#define MOTOR_SPEED_MIN     (-MOTOR_SPEED_MAX)

/* raw PWM 接口 (-MOTOR_RAW_PWM_MAX .. +MOTOR_RAW_PWM_MAX) 的满量程 */
#ifndef MOTOR_RAW_PWM_MAX
#define MOTOR_RAW_PWM_MAX    ROBOT_PWM_MAX
#endif

/* 以下两个留给 SpeedLoop 做编译期契约检查 */
#ifndef MOTOR_PWM_ABS_MAX
#define MOTOR_PWM_ABS_MAX    ROBOT_PWM_MAX
#endif
#ifndef MOTOR_PWM_RAW_PERIOD
#define MOTOR_PWM_RAW_PERIOD ROBOT_PWM_PERIOD
#endif

/* 实验开关区: 右轮千分比配平 (默认关闭; 1000=不配平, 见 Docs/踩坑记录.md) */
/* #define MOTOR_RIGHT_TRIM 1000 */

/*
 * 以 raw PWM 直接驱动两路后轮; 内部按 240 换算成百分比再写 TIM1。
 * 前置: Motor_Init() 已执行。副作用: 更新电机状态并写比较寄存器。
 */
void Motor_SetPwmRaw(int16_t left, int16_t right);

void Motor_Init(void);

/* 设置单个逻辑电机速度 (-100..100), 立即更新 PWM */
void Motor_Set(int motor, int16_t speed);

/* 一次写入四个通道, 立即更新 PWM */
void Motor_SetAll(int16_t lf, int16_t lr, int16_t rf, int16_t rr);

/* 左右两路直接给速度 (-100..100) */
void Motor_Drive(int16_t left_speed, int16_t right_speed);

/* 两路断电滑行 (方向线全低, PWM=0) */
void Motor_StopAll(void);

/* 两路刹车 (方向线全高, PWM=满占空比) */
void Motor_BrakeAll(void);

/* 按当前各通道速度刷新 PWM 比较值 (Motor_Set* 已自动调用) */
void Motor_Update(void);

void Motor_SetPwmFrequency(uint32_t freqHz);
uint32_t Motor_GetPwmFrequency(void);

int16_t Motor_GetSpeed(int motor);

/* 紧急关断: 关 MOE/CCER/CR1 并把方向线拉低 (HardFault/致命错误用) */
void Motor_EmergencyStop(void);

/* 台架/诊断用: 指定某些方向脚不参与配置和输出 (按位或 GPIO_Pin_x) */
void     Motor_ExcludeDirPins(uint16_t pinMask);
uint16_t Motor_GetExcludedDirPins(void);
uint16_t Motor_GetDirPinMask(int motor);

#endif
