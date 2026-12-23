#ifndef __BOARD_H
#define __BOARD_H

/*
 * =====================================================================
 * Board —— 按键、LED、看门狗与复位原因
 * ---------------------------------------------------------------------
 * 所属层次 : 板级
 * 调用节拍 : 5ms 按键扫描 / 主循环刷灯 / 主循环喂狗
 * 输入     : PA0 按键(低有效) · PC13 LED(低点亮) · IWDG
 * 输出     : 按键事件 · LED 状态 · 复位原因
 * 关键参数 : 消抖 20ms · 看门狗 1s (LSI 40kHz / 64 / 1250)
 * 硬件依赖 : PA0 按键 · PC13 LED · IWDG
 * =====================================================================
 */

#include "stm32f10x.h"

#define KEY_EVENT_NONE      0
#define KEY_EVENT_PRESS     1
#define KEY_EVENT_RELEASE   2

#define BOARD_RESET_UNKNOWN 0
#define BOARD_RESET_POWERON 1
#define BOARD_RESET_WATCHDOG 2
#define BOARD_RESET_SOFTWARE 3

void Board_Init(void);

/* 扫描 PA0, 返回本拍产生的 KEY_EVENT_* (无事件返回 NONE) */
uint8_t Board_KeyScan(void);

/* 最近一次按下按键的 tick (ms) */
uint32_t Board_GetLastPressMs(void);

void Led_On(void);
void Led_Off(void);
void Led_Toggle(void);

/* 设置周期闪烁; periodMs=0 无效, onMs 会被限制到 periodMs 以内 */
void Led_Blink(uint32_t periodMs, uint32_t onMs);
/* 主循环调用, 按闪烁参数刷新 LED */
void Board_LedRefresh(void);

void Board_WatchdogInit(void);
void Board_WatchdogKick(void);

/* 读取并清除复位原因标志 */
uint8_t Board_GetResetCause(void);

/* 异常兜底: 立刻关电机并点亮 LED, 不返回前可配合死循环使用 */
void Board_FatalStop(void);

#endif
