#include "stm32f10x_it.h"
#include "Tick.h"
#include "Serial.h"
#include "Board.h"
#include "SpeedLoop.h"

/*
 * 中断入口:
 *   SysTick  1ms  : Tick_Inc() 计时 + SpeedLoop_Tick1ms()(速度环在中断内分频到 10ms)
 *   异常/Fault     : Board_FatalStop() 停车后死循环, 等看门狗复位
 *   USART3         : Serial_IsrHandler() 接收字节入环形缓冲
 */

void NMI_Handler(void)
{
}

void HardFault_Handler(void)
{
    Board_FatalStop();
    while (1) {
        /* 等独立看门狗复位 */
    }
}

void MemManage_Handler(void)
{
    Board_FatalStop();
    while (1) {
    }
}

void BusFault_Handler(void)
{
    Board_FatalStop();
    while (1) {
    }
}

void UsageFault_Handler(void)
{
    Board_FatalStop();
    while (1) {
    }
}

void SVC_Handler(void)
{
}

void DebugMon_Handler(void)
{
}

void PendSV_Handler(void)
{
}

/* 1ms 系统节拍: 计时 + 速度环节拍 */
void SysTick_Handler(void)
{
    Tick_Inc();
    SpeedLoop_Tick1ms();
}

/* 蓝牙串口接收 */
void USART3_IRQHandler(void)
{
    Serial_IsrHandler();
}
