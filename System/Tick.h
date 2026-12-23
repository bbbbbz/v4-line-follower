#ifndef __TICK_H
#define __TICK_H

/*
 * =====================================================================
 * Tick —— 1ms 系统时基与微秒延时
 * ---------------------------------------------------------------------
 * 所属层次 : 系统
 * 调用节拍 : SysTick 1ms 中断 / 按需
 * 输入     : SysTick 中断 · TIM2 计数器
 * 输出     : Tick_GetMs / Tick_ElapsedMs / Tick_DelayMs / Tick_DelayUs
 * 关键参数 : SysTick 1ms · TIM2 1MHz 计数 (DelayUs 用)
 * 硬件依赖 : SysTick · TIM2
 * =====================================================================
 */

#include "stm32f10x.h"

void     Tick_Init(void);

/* SysTick_Handler 中调用 */
void     Tick_Inc(void);

uint32_t Tick_GetMs(void);

uint32_t Tick_ElapsedMs(uint32_t start);

uint8_t  Tick_TimeoutMs(uint32_t start, uint32_t ms);

void     Tick_DelayMs(uint32_t ms);

void     Tick_DelayUs(uint32_t us);

#endif
