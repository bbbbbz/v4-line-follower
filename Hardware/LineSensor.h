#ifndef __LINESENSOR_H
#define __LINESENSOR_H

/*
 * =====================================================================
 * LineSensor —— 8 路循迹传感器 (分时复用 ADC 选通 + 单路数字输出)
 * ---------------------------------------------------------------------
 * 所属层次 : 感知
 * 调用节拍 : 5ms (主控制拍); DumpRawLevels 用于台架诊断
 * 输入     : AD0/AD1/AD2 选通地址, OUT 数字输出
 * 输出     : bit0=S1 .. bit7=S8 的 8 位压线掩码
 * 关键参数 : LINE_ACTIVE_LEVEL=0 (白线); 2 帧一致滤波; 选通稳定 50us
 * 硬件依赖 : AD0=PB0 · AD1=PB1 · AD2=PA4 · OUT=PA5
 * =====================================================================
 */

#include "stm32f10x.h"

/* 压线有效电平: 0=白线底, 1=黑线底 (可用蓝牙 H/B 临时切换) */
#ifndef LINE_ACTIVE_LEVEL
#define LINE_ACTIVE_LEVEL     0
#endif

/* 需要连续采样到相同结果多少帧才更新输出 (2 = 消抖) */
#ifndef LINE_FILTER_SAMPLES
#define LINE_FILTER_SAMPLES   2U
#endif

/* 切换通道后等待模拟开关稳定的时间 (us) */
#ifndef LINE_MUX_SETTLE_US
#define LINE_MUX_SETTLE_US    50U
#endif

/* 8 个通道对应的选通地址, 按 S1..S8 顺序 */
#ifndef LINE_CH_ADDR_LIST
#define LINE_CH_ADDR_LIST     0U, 1U, 2U, 3U, 4U, 5U, 6U, 7U
#endif

#define LINE_SENSOR_COUNT     8U
#define LINE_SENSOR_MASK      0xFFU
#define LINE_SENSOR_TOP_BIT   7

#define LINE_SENSOR_S1        (1U << 0)
#define LINE_SENSOR_S2        (1U << 1)
#define LINE_SENSOR_S3        (1U << 2)
#define LINE_SENSOR_S4        (1U << 3)
#define LINE_SENSOR_S5        (1U << 4)
#define LINE_SENSOR_S6        (1U << 5)
#define LINE_SENSOR_S7        (1U << 6)
#define LINE_SENSOR_S8        (1U << 7)

#define LINE_EDGE_NONE        0xFFU

void LineSensor_Init(void);

/* 运行时切换压线有效电平 (0=白线, 1=黑线), 并重置滤波状态 */
void    LineSensor_SetActiveLevel(uint8_t level);
uint8_t LineSensor_GetActiveLevel(void);

/* 读取经消抖滤波后的 8 位掩码 (5ms 主循环用) */
uint8_t LineSensor_ReadAll(void);

/* 不经滤波的单次采样 (测试/诊断用) */
uint8_t LineSensor_ReadAllRaw(void);

/* 输出 8 路原始电平 (未按 active 电平换算), 用于 SENSOR dump */
void LineSensor_DumpRawLevels(uint8_t *lv);

/* 返回最近一次滤波结果里某一位 (0..7) */
uint8_t LineSensor_Read(uint8_t ch);

void LineSensor_ResetFilter(void);

uint8_t LineSensor_IsAllWhite(uint8_t sensorMask);
uint8_t LineSensor_IsAllBlack(uint8_t sensorMask);
uint8_t LineSensor_CountActive(uint8_t sensorMask);
/* 最左/最右亮灯的下标 (S1=0..S8=7), 全灭返回 LINE_EDGE_NONE */
uint8_t LineSensor_GetLeftEdge(uint8_t sensorMask);
uint8_t LineSensor_GetRightEdge(uint8_t sensorMask);

#endif
