#ifndef __ROBOTSPEC_H
#define __ROBOTSPEC_H

/*
 * =====================================================================
 * RobotSpec —— 整车机械、电气与调度参数的唯一事实源
 * ---------------------------------------------------------------------
 * 所属层次 : 公共配置
 * 调用节拍 : 编译期常量
 * 输入     : 无
 * 输出     : Encoder / Odometer / Motor / Drive / SpeedLoop / TurnCtl / main 共享引用
 * 关键参数 : 轮周长 141mm · 每圈 812 计数 · 轮距 152mm · PWM 满量程 255 · 有效上限 240
 * 硬件依赖 : N20 减速电机(29:1) + 7 脉冲正交编码器 · TB6612 双路 H 桥
 * =====================================================================
 * 量纲约定:
 *   长度 mm / um；角度 x10(0.1°)，正 = 右转；速度 百分比(-100..100)；
 *   轮速 计数/10ms；PWM 0..255；时间 ms / us。
 * 修改这里之前，先确认对应模块的 #ifndef 保护没有在别处覆盖同名宏。
 */

/* ---------- 机械与编码器 ---------- */
#ifndef ROBOT_WHEEL_CIRC_UM
#define ROBOT_WHEEL_CIRC_UM          141000L   /* 驱动轮滚动周长, um */
#endif
#ifndef ROBOT_WHEEL_CIRC_MM
#define ROBOT_WHEEL_CIRC_MM          141.0f
#endif
#ifndef ROBOT_TRACK_WIDTH_MM
#define ROBOT_TRACK_WIDTH_MM         152.0f    /* 左右轮中心距, mm */
#endif
#ifndef ROBOT_ENC_PULSES_PER_REV
#define ROBOT_ENC_PULSES_PER_REV     7         /* 电机轴每转脉冲数 */
#endif
#ifndef ROBOT_ENC_GEAR_RATIO
#define ROBOT_ENC_GEAR_RATIO         29        /* 减速比 29:1 */
#endif
#ifndef ROBOT_ENC_QUAD_MULT
#define ROBOT_ENC_QUAD_MULT          4         /* AB 相四倍频 */
#endif
#define ROBOT_COUNTS_PER_OUTPUT_REV  \
    (ROBOT_ENC_PULSES_PER_REV * ROBOT_ENC_GEAR_RATIO * ROBOT_ENC_QUAD_MULT)  /* 812 */

/* ---------- 电机与 PWM ---------- */
#ifndef ROBOT_PWM_PERIOD
#define ROBOT_PWM_PERIOD             255       /* 定时器 PWM 满量程 (ARR) */
#endif
#ifndef ROBOT_PWM_MAX
#define ROBOT_PWM_MAX                240       /* 允许输出的最大 PWM (留余量) */
#endif
#ifndef ROBOT_SPEED_MAX
#define ROBOT_SPEED_MAX              100       /* 百分比速度上限 */
#endif

/* ---------- 调度周期 ---------- */
#ifndef ROBOT_CONTROL_PERIOD_MS
#define ROBOT_CONTROL_PERIOD_MS      5U        /* 主控制拍 */
#endif
#ifndef ROBOT_SPEED_PERIOD_MS
#define ROBOT_SPEED_PERIOD_MS        10U       /* 速度环拍 */
#endif
#ifndef ROBOT_REPORT_PERIOD_MS
#define ROBOT_REPORT_PERIOD_MS       50U       /* 状态日志拍 */
#endif

#endif
