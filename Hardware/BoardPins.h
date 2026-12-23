#ifndef __BOARDPINS_H
#define __BOARDPINS_H

/*
 * =====================================================================
 * BoardPins —— 引脚重映射总开关
 * ---------------------------------------------------------------------
 * 所属层次 : 板级配置
 * 调用节拍 : 编译期常量
 * 输入     : 无
 * 输出     : Encoder 初始化时按此决定是否打开 AFIO 重映射
 * 关键参数 : 默认全部为 0 (使用硬件默认引脚)
 * 硬件依赖 : 左编码器 TIM4 PB6/PB7 · 右编码器 TIM3 PA6/PA7 · MPU6050 软件 I2C PB3/PB4
 * =====================================================================
 * 注意: 新车主板 PB3/PB4 已让给 IMU 的 SDA/SCL, 不要再打开编码器重映射,
 *       否则会与 IMU 抢线。这两个宏只作为旧板兼容入口保留。
 */

#include "stm32f10x.h"

/* 右编码器重映射: 0=PA6/PA7 默认脚, 1=临时重映射 */
#ifndef BOARD_RIGHT_ENC_REMAP
#define BOARD_RIGHT_ENC_REMAP       0
#endif

/* 左编码器重映射: 0=PB6/PB7 默认脚, 1=临时重映射 */
#ifndef BOARD_LEFT_ENC_REMAP
#define BOARD_LEFT_ENC_REMAP        0
#endif

/* 旧代码里的两个别名, 统一转发到上面的总开关 */
#ifndef ENC_RIGHT_PARTIAL_REMAP
#define ENC_RIGHT_PARTIAL_REMAP     BOARD_RIGHT_ENC_REMAP
#endif
#ifndef ENC_LEFT_PARTIAL_REMAP
#define ENC_LEFT_PARTIAL_REMAP      BOARD_LEFT_ENC_REMAP
#endif

#endif
