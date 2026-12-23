#ifndef __LINESENSOR_H
#define __LINESENSOR_H

#include "stm32f10x.h"

/*
 * 灰度巡线传感器驱动 —— YB-MVX05 八路分时复用模块（实车唯一形态）
 * =====================================================================
 * 接线（2026-12-15 实车确认）：
 *   AD0 -> PB0   推挽输出
 *   AD1 -> PB1   推挽输出
 *   AD2 -> PA4   推挽输出
 *   OUT -> PA5   浮空输入
 *   5V  -> 3V3   GND -> GND（必须共地）
 *
 * 为什么 OUT 不接 PA12：
 *   PA12 是 USB_DP，最小系统板焊了 1.5k 上拉到 3.3V。模块弱低电平经它
 *   分压被抬到约 2.0V，正好落在 STM32 输入门限灰区（VIL<=0.8V、
 *   VIH>=2.0V），GPIO 恒读高，8 路全判"不压线"。PA5 无板载上拉，
 *   且全工程空闲（PWM/编码器/IMU/蓝牙/电机方向均不占）。
 *
 * 采样顺序：写 3 位地址 -> 等 LINE_MUX_SETTLE_US -> 读 OUT，扫 8 次拼帧。
 * 掩码位序：bit0=S1(最左) ... bit7=S8(最右)，压线=1，高位无保留位。
 * 极性：LINE_ACTIVE_LEVEL = 1 压线=高电平（黑线，当前实车）；0 压线=低电平。
 *       整个工程只在驱动读取处做一次极性换算，上层统一看到"压线=1"。
 */

/* 压线时的 OUT 电平：1=高电平（黑线），0=低电平（白线）。 */
#ifndef LINE_ACTIVE_LEVEL
#define LINE_ACTIVE_LEVEL     1   /* 2026-12-17 切回黑线(压线=高) */
#endif

/*
 * 整帧一致性滤波：连续 N 次读到同一个"新值"才更新稳定值（<=1 直通）。
 * 作用对象是整帧掩码，不是单通道，上层手感/参数无需重调。
 */
#ifndef LINE_FILTER_SAMPLES
#define LINE_FILTER_SAMPLES   2U
#endif

/* 地址切换后的稳定等待时间（us），必须"写地址 -> 等 -> 读 OUT" */
#ifndef LINE_MUX_SETTLE_US
#define LINE_MUX_SETTLE_US    50U
#endif

/* 通道号(0..7) -> 模块地址(0..7)，默认标准二进制，顺序即掩码位序 */
#ifndef LINE_CH_ADDR_LIST
#define LINE_CH_ADDR_LIST     0U, 1U, 2U, 3U, 4U, 5U, 6U, 7U
#endif

#define LINE_SENSOR_COUNT     8U
#define LINE_SENSOR_MASK      0xFFU
#define LINE_SENSOR_TOP_BIT   7

/* 传感器位掩码：bit0=S1(最左) ... bit7=S8(最右)，压线为 1 */
#define LINE_SENSOR_S1        (1U << 0)
#define LINE_SENSOR_S2        (1U << 1)
#define LINE_SENSOR_S3        (1U << 2)
#define LINE_SENSOR_S4        (1U << 3)
#define LINE_SENSOR_S5        (1U << 4)
#define LINE_SENSOR_S6        (1U << 5)
#define LINE_SENSOR_S7        (1U << 6)
#define LINE_SENSOR_S8        (1U << 7)

/* GetLeftEdge / GetRightEdge 在全白(没有压线通道)时的返回值 */
#define LINE_EDGE_NONE        0xFFU

/* 初始化 GPIO 并把滤波器对齐到当前瞬时值 */
void LineSensor_Init(void);

/*
 * 读取滤波后的整帧掩码（压线位=1）。
 * 控制环每个周期只调用一次，不要重复调用，否则同一帧会被滤波两次。
 */
uint8_t LineSensor_ReadAll(void);

/* 读取未经滤波的瞬时值，仅供诊断观察，不改变滤波状态 */
uint8_t LineSensor_ReadAllRaw(void);

/*
 * 诊断专用（台架 xs 命令）：逐路输出 OUT 引脚的原始电平到 lv[8]。
 * 原始电平 = GPIO_ReadInputDataBit 直接读数，不做极性换算、不做滤波。
 * lv[ch] 只会是 0 或 1，位序同掩码（ch=0 最左）。
 */
void LineSensor_DumpRawLevels(uint8_t *lv);

/*
 * 读取单路滤波后的结果：压线返回 1，未压线返回 0。
 * 不采样，取自最近一次 ReadAll 的稳定值。
 */
uint8_t LineSensor_Read(uint8_t ch);

/* 复位滤波器：稳定值直接置为当前瞬时值 */
void LineSensor_ResetFilter(void);

/* 纯函数判定辅助 */
uint8_t LineSensor_IsAllWhite(uint8_t sensorMask);
uint8_t LineSensor_IsAllBlack(uint8_t sensorMask);
uint8_t LineSensor_CountActive(uint8_t sensorMask);
uint8_t LineSensor_GetLeftEdge(uint8_t sensorMask);
uint8_t LineSensor_GetRightEdge(uint8_t sensorMask);

#endif
