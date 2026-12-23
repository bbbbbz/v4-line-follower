#ifndef __SERIAL_H
#define __SERIAL_H

/*
 * =====================================================================
 * Serial —— 蓝牙调试串口 (USART3)
 * ---------------------------------------------------------------------
 * 所属层次 : 板级
 * 调用节拍 : 中断收发 / 按需发送
 * 输入     : USART3 RX (PB11) 中断
 * 输出     : USART3 TX (PB10) 中断发送
 * 关键参数 : 115200 8N1 · RX 环 64B · TX 环 512B · 固定 TXE 中断发送
 * 硬件依赖 : USART3 (PB10=TX, PB11=RX), 中断 USART3_IRQn
 * =====================================================================
 */

#include "stm32f10x.h"

#define SERIAL_RX_BUFFER_SIZE   64U

void Serial_Init(void);

void Serial_SendByte(uint8_t byte);
void Serial_SendString(const char *str);

void Serial_SendInt(int32_t value);
void Serial_SendUint(uint32_t value);

/* 发送十六进制, digits=1..8 (0 或超范围按 8 位处理) */
void Serial_SendHex(uint32_t value, uint8_t digits);

/* 从 RX 环取 1 字节; 返回 1 表示取到, 0 表示空 */
uint8_t Serial_GetRxData(uint8_t *data);

/* RX 环中尚未取走的字节数 */
uint16_t Serial_GetRxCount(void);

/* TX 环中尚未发出的字节数 */
uint16_t Serial_GetTxPending(void);

/* TX 环满导致阻塞的次数 (诊断用) */
uint32_t Serial_GetTxStallCount(void);

/* 等待 TX 环发空 */
void Serial_Flush(void);

/* 以下三个供 USART3_IRQHandler 调用 */
void Serial_IsrPush(uint8_t byte);
void Serial_IsrHandler(void);
uint8_t Serial_IsrTxNext(void);

#endif
