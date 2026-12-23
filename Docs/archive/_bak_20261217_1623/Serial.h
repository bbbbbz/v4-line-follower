#ifndef __SERIAL_H
#define __SERIAL_H

#include "stm32f10x.h"

/*
 * 串口调试层 (USART1, 115200)
 * ---------------------------------------------------------------
 *   PA9  -> TX  (接 USB-TTL 的 RX)
 *   PA10 -> RX  (接 USB-TTL 的 RX)
 *   波特率 115200, 8N1
 *
 * 与 v1 的关键差别:
 *   1. 发送前先等 TXE, 只在发送寄存器空时才写入,
 *      避免覆盖尚未移入移位寄存器的上一个字节;
 *   2. 接收改为环形缓冲区 + 溢出保护, 连续来数据不会丢;
 *   3. 接收异常(溢出/帧错)会清标志, 避免中断反复触发;
 *   4. 打印不再依赖 vsnprintf / malloc, 改为自实现的整数格式化,
 *      既省 Flash 又省栈, 也不会把 _sbrk 拖进链接。
 */

/* 接收环形缓冲区大小, 必须是 2 的幂 */
#define SERIAL_RX_BUFFER_SIZE   64U

void Serial_Init(void);

void Serial_SendByte(uint8_t byte);
void Serial_SendString(const char *str);

/* 发送有符号/无符号十进制整数 */
void Serial_SendInt(int32_t value);
void Serial_SendUint(uint32_t value);

/* 最多 8 位十六进制, 不足位补 0 */
void Serial_SendHex(uint32_t value, uint8_t digits);

/* 取一个已接收字节, 返回 1 表示取到 */
uint8_t Serial_GetRxData(uint8_t *data);

/* 缓冲区中待处理的字节数 */
uint16_t Serial_GetRxCount(void);

/*
 * ===== 发送控制 (2026-11-07 新增, 配合 Serial.c 的 SERIAL_TX_INTERRUPT_MODE) =====
 *
 * 中断发送模式下 Serial_SendByte 是非阻塞的: 把字节放进缓冲区就返回。
 * 下面两个接口用于观察排队情况; 阻塞模式下恒返回 0, 调用方无需分支。
 */

/* 还有多少字节在发送队列里等着 */
uint16_t Serial_GetTxPending(void);

/* 因发送缓冲区满而被迫等待的累计次数(阻塞模式恒为 0) */
uint32_t Serial_GetTxStallCount(void);

/* 等待发送队列清空。中断模式下用于确保输出完整; 阻塞模式下为空操作。 */
void Serial_Flush(void);

/* 中断内部使用: 写入接收缓冲区 */
void Serial_IsrPush(uint8_t byte);

/* 由 USART1 中断调用, 处理接收与错误标志 */
void Serial_IsrHandler(void);

/* 由中断调用: 送出一个待发字节, 返回 0 表示队列已空(阻塞模式下不使用) */
uint8_t Serial_IsrTxNext(void);

#endif
