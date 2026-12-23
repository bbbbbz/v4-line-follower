#ifndef __BOARD_H
#define __BOARD_H

#include "stm32f10x.h"

/*
 * 板载指示、按键与看门狗
 * ---------------------------------------------------------------
 *   LED  : PC13 (最小系统板板载 LED, 低电平点亮)
 *   KEY  : PA0 (按下接 GND, 内部上拉, 用于启动/停止循迹)  [TB6612 新车由 PB12 改为 PA0]
 *
 * 与 v1 的关键差别:
 *   1. 按键扫描改为非阻塞状态机, 不再用 while 等松手,
 *      按下去就能立即生效, 也不会把控制环卡住;
 *   2. 新增独立看门狗 (IWDG), 主循环正常喂狗, 跑飞后自动复位;
 *   3. 新增 Board_FatalStop(), 供 HardFault 等异常处理里紧急停车。
 */

/* 按键事件 */
#define KEY_EVENT_NONE      0
#define KEY_EVENT_PRESS     1   /* 按下(已消抖) */
#define KEY_EVENT_RELEASE   2   /* 松开 */

/* 复位原因, 便于上电后通过串口确认是否被看门狗复位过 */
#define BOARD_RESET_UNKNOWN 0
#define BOARD_RESET_POWERON 1
#define BOARD_RESET_WATCHDOG 2
#define BOARD_RESET_SOFTWARE 3

void Board_Init(void);

/* 周期调用(建议 5~10ms), 内部做消抖与边沿检测, 立即返回 */
uint8_t Board_KeyScan(void);

/* 上一次按下的时间戳, 供长按等扩展使用 */
uint32_t Board_GetLastPressMs(void);

void Led_On(void);
void Led_Off(void);
void Led_Toggle(void);

/* 非阻塞闪烁: 周期 periodMs 内亮 onMs 毫秒, 需在主循环里调用 Board_LedRefresh() */
void Led_Blink(uint32_t periodMs, uint32_t onMs);
void Board_LedRefresh(void);

/* 独立看门狗 */
void Board_WatchdogInit(void);
void Board_WatchdogKick(void);

/* 读取并清除复位原因 */
uint8_t Board_GetResetCause(void);

/* 异常时的紧急停车: 只做寄存器级操作, 可在 HardFault 中安全调用 */
void Board_FatalStop(void);

#endif
