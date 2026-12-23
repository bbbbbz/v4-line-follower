#ifndef __BOARDPINS_H
#define __BOARDPINS_H

#include "stm32f10x.h"

/*
 * 板级接线开关 (跨模块共享的"这根线现在接在哪")
 * =================================================================
 * 只放**被两个以上模块同时引用**的接线决定。单模块自己的引脚定义
 * 仍留在各自头文件里, 不要往这里堆。
 *
 * ===== 2026-11-11: 右编码器改走 TIM3 部分重映射 =====
 *
 * 背景(实测证据链, 不要凭记忆推翻):
 *   - 拔掉右编码器 A 线后, PA0/PA1/PA7 都被内部上拉拉到 1, 只有 PA6
 *     仍读 0 => 不是"编码器在主动拉低", 是 PA6 这个网络对地漏电。
 *   - 把 PA5(右电机 IN4) 和 PA4 分别拉高, PA6 都不跟随 (p5=10 p4=10)
 *     => 排除相邻脚连锡, 漏电在芯片内部或焊盘, 内部 40k 上拉打不过。
 *   - TIM3 的 SMCR=3 / CCMR1=0000F1F1 / CCER=0 全部正确, 计数器却只在
 *     0000<->FFFF 间 ±1 摆 => 只有一路边沿, 与上述结论一致。
 *
 * 结论: PA6 已损坏, 只能换引脚。TIM3 的部分重映射把 CH1/CH2 移到
 *       PB4/PB5, 但 PB5 原本是传感器 OUT, 所以 OUT 必须同时挪走。
 *
 * 改线清单(3 根):
 *   右编码器 A : PA6 -> PB4
 *   右编码器 B : PA7 -> PB5
 *   传感器 OUT : PB5 -> PB13
 *
 * =0: 全部保持原样(PA6/PA7 + OUT=PB5), 用于 A/B 对照与单元测试。
 * =1: 上面这套新接线。默认 1。
 *
 * 注意 PB4 复位后是 NJTRST, 所以打开重映射时必须同时执行
 * GPIO_Remap_SWJ_JTAGDisable(只关 JTAG, 保留 SWD)。详见 Encoder.c。
 */
/*
 * ===== TB6612 新车 (2026-12-15): 两个重映射宏都置 0 =====
 * 老车(PA6 损坏 + L298N 换线)需要把编码器重映射到 PA15/PB3、PB4/PB5,
 * 新车编码器走默认脚(左 TIM4 PB6/PB7、右 TIM3 PA6/PA7), 用不着重映射。
 * 更关键: PB3/PB4 在新车是 IMU 的软件 I2C 脚, 开着重映射会抢走这两根线。
 */
#ifndef BOARD_RIGHT_ENC_REMAP
#define BOARD_RIGHT_ENC_REMAP       0
#endif

/*
 * ===== v8p6 (2026-12-07): 左编码器改走 TIM2 部分重映射 PA15/PB3 =====
 *
 * 背景: 换回 L298N 后实车日志 enc= 左轮 810 行恒 0、odo=2(自判左轮死),
 *       而线实际接在 PA15/PB3 —— v8p3~v8p5 的 Encoder.c 仍读 PA0/PA1
 *       (TIM2 默认映射), 代码与接线不符, 左路永远收不到脉冲。
 *       PA0/PA1 在 12V 电机线事故中已被打穿(v9p08 同款故障), 不再使用。
 *
 * =0: 左编码器留在 PA0/PA1 (坏脚, 仅 A/B 对照)
 * =1: 左编码器走 PA15/PB3, 默认 1。
 *
 * A 相 PA15 (GPIOA) / B 相 PB3 (GPIOB) 跨两个端口, Encoder_Init 必须
 * 分两次 GPIO_Init; PA15/PB3 是 JTAG 脚, 靠 SWJ_CFG=010 关 JTAG 后用,
 * 与右编码器 PB4/PB5 共用同一次 AFIO->MAPR 写入(详见 Encoder.c)。
 */
#ifndef BOARD_LEFT_ENC_REMAP
#define BOARD_LEFT_ENC_REMAP        0
#endif

/* Encoder.h 里的旧名保持可用, 避免已有代码/文档引用失效 */
#ifndef ENC_RIGHT_PARTIAL_REMAP
#define ENC_RIGHT_PARTIAL_REMAP     BOARD_RIGHT_ENC_REMAP
#endif
#ifndef ENC_LEFT_PARTIAL_REMAP
#define ENC_LEFT_PARTIAL_REMAP      BOARD_LEFT_ENC_REMAP
#endif

#endif /* __BOARDPINS_H */
