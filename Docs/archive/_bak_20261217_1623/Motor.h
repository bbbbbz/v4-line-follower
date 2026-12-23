#ifndef __MOTOR_H
#define __MOTOR_H

#include "stm32f10x.h"

/*
 * 四驱电机驱动层 (L298N / TB6612 等"方向线 + PWM 使能"型 H 桥)
 * ---------------------------------------------------------------
 * 引脚分配 (STM32F103C8T6):
 *   电机       PWM(EN)       IN1     IN2
 *   左前(LF)   PB6/TIM4_CH1  PA0     PA1
 *   左后(LR)   PB7/TIM4_CH2  PA2     PA3
 *   右前(RF)   PB8/TIM4_CH3  PA4     PA5
 *   右后(RR)   PB9/TIM4_CH4  PA6     PA7
 *
 * ===== V5 重要变更: 方向线引脚现在可被"征用" (2026-11-04) =====
 *
 * V5 为了接两路硬件正交编码器, 需要 PA0/PA1 (TIM2_CH1/CH2) 与
 * PA6/PA7 (TIM3_CH1/CH2) 这四个脚。它们在本表里是"左前"与"右后"的
 * 方向线。因此本层新增 MOTOR_DIR_PIN_OVERRIDE 机制:
 *
 *   由 Drive 层(或 Encoder 层)在调用 Motor_Init() **之前** 通过
 *   Motor_ExcludeDirPins(mask) 声明"这些方向线脚不要配置成推挽输出,
 *   也不要写它们"。被排除的通道方向线读写全部变成空操作。
 *
 *   为什么必须这样做: 若 Motor_Init() 照旧把 PA0~PA7 全设成
 *   Out_PP, 就会把编码器的输入脚覆盖成输出, 并把定时器通道从
 *   复用输入抢走 —— 表现是"编码器读数恒为 0"或"计数疯狂跳变",
 *   而且现象与接线错误一模一样, 极难排查。
 *
 *   两驱默认只用 左后/右前 两个通道, 因此排除左前(PA0/PA1)与
 *   右后(PA6/PA7)的方向线, 正好把四个编码器脚让出来。
 *
 * 接线说明 (与 v1 一致, 请按此接线, 不要按只用一个通道的老接法):
 *   每个电机都必须占用 H 桥的**一个独立通道**(1 根 PWM + 2 根方向线),
 *   四个电机共 4 个通道, 所以需要两块 L298N (每块 2 通道)。
 *   若把同侧两个电机的方向线并在一起共用一个通道, 本层无法分别控制,
 *   同侧两轮会失去独立调速能力。
 *
 * 与 v1 的关键差别:
 *   1. Motor_StopAll/Motor_BrakeAll 不再逐个电机调用 Motor_Update(),
 *      避免一次操作里重复写 16 次比较寄存器;
 *   2. 新增 Motor_EmergencyStop(), 纯寄存器实现, 可在异常处理里调用;
 *   3. PWM 频率可通过 Motor_SetPwmFrequency() 调整 (L298N 建议 1~5kHz);
 *   4. 增加方向一致性配置, 便于按实际机械安装翻转单个轮子;
 *   5. V5: 新增 Motor_ExcludeDirPins(), 把指定通道的方向线让给编码器。
 */

/* 电机编号, 与内部 motorPin 数组顺序一致 */
#define MOTOR_LEFT_FRONT    0
#define MOTOR_LEFT_REAR     1
#define MOTOR_RIGHT_FRONT   2
#define MOTOR_RIGHT_REAR    3

/* 速度范围 */
#define MOTOR_SPEED_MAX     100
#define MOTOR_SPEED_MIN     (-100)

/*
 * ===== v8p3: V9 速度环 raw PWM 通路适配 (L298N) =====
 *
 * V9.06 的 SpeedLoop 输出 -SL_MAX_PWM~+SL_MAX_PWM (默认 ±240) 的 raw PWM,
 * 经 Motor_SetPwmRaw() 直给 H 桥。AT8236 那套 raw 是绝对 CCR 刻度,
 * L298N 这层的 motorSpeed[] 是 -100~+100 百分比 —— 两者不同。
 *
 * 适配: 把 raw 按 MOTOR_RAW_PWM_MAX 归一到百分比, 写进现有 motorSpeed[],
 * 复用原有方向线 + Motor_SpeedToCompare() 映射。这样速度环 PID 输出的
 * raw 240 对应 L298N 的 100% 占空比, 0 对应停止, 中间线性。
 *
 * 注意: V9 的 SL_COUNTS_AT_100 等标定值是 AT8236+3S 那套的参数,
 * 换 L298N + 新电机后必须用 tune_closed.py 重新标定 (目标就是让这些参数
 * 匹配新硬件)。这里只负责"让速度环能驱动 L298N", 不预设标定结果。
 */
#ifndef MOTOR_RAW_PWM_MAX
#define MOTOR_RAW_PWM_MAX    240     /* 与 SpeedLoop.h 的 SL_MAX_PWM 保持一致 */
#endif
/* v8p3: V9 SpeedLoop.c 编译期契约要求的宏 (L298N 下只为契约与换算语义) */
#ifndef MOTOR_PWM_ABS_MAX
#define MOTOR_PWM_ABS_MAX    240     /* raw PWM 绝对上限, 与 SL_MAX_PWM 一致 */
#endif
#ifndef MOTOR_PWM_RAW_PERIOD
#define MOTOR_PWM_RAW_PERIOD 255     /* raw PWM 满量程基准, 与 SL_PWM_PERIOD 一致 */
#endif
#ifndef MOTOR_PWM_LIMIT
#define MOTOR_PWM_LIMIT      130     /* 旧百分比通路满量程(V9 语义, L298N 下仅契约用) */
#endif
void Motor_SetPwmRaw(int16_t left, int16_t right);

/*
 * ===== 右轮静态配平 (2026-11-09) —— 【默认关闭, 保留备用】 =====
 *
 * 这个开关用来补偿两个电机硬件不一致导致的转速差。
 *
 * ── 什么时候需要启用 ──
 *   1) 架空/直线行驶时, 串口 enc= 的左右累计相差 > 5%(持续稳定段,
 *      不是起步瞬态); 或万用表量到两轮电压持续相差 > 5%;
 *   2) 车明显跑不直, 循迹 PID 一直在单向修正、画龙。
 *
 * ── 什么时候不要动(重要) ──
 *   2026-11-09 实测(12-39-16 日志, trim=1000):
 *     左 -16089 / 右 -15862 → R/L = 0.986, 只差 1.4%;
 *     电压 1.840V / 1.865V, 只差 1.3%。
 *   稳定段右轮甚至略快 1~2%。这点差异循迹 PID 自己就能吸收,
 *   **不需要也不应该配平**。
 *
 * ── 之前调过头的教训(别再犯) ──
 *   曾按编码器计数比线性外推: 1331 → 430。
 *   430 把右轮 PWM 压到 70*0.43≈30, 低于这台电机的启动死区
 *   (实测 60 都推不动) → 右轮**完全不转**(12-30-04 日志右轮 enc 全 0)。
 *   根因: 电机转速与占空比之间有死区, 不是线性关系, 不能用比值外推。
 *   正确做法: 只改 ±100 小步试, 每步都确认两轮都还在转。
 *
 * ── 当前状态 ──
 *   下面这行默认注释 = 不配平(Motor.c 里用 #ifdef 判断, 未定义就不生效)。
 *   要启用时: 取消注释, 填一个接近 1000 的值(如 950/1050), 重新编译。
 */
/* #define MOTOR_RIGHT_TRIM    1000 */   /* 千分比, 1000 = 不配平; 默认关闭 */

void Motor_Init(void);

/* 单电机调速: speed 取 -100 ~ +100, 正=前进, 负=后退, 0=停止(滑行) */
void Motor_Set(int motor, int16_t speed);

/* 四个电机一次性赋值 (左前, 左后, 右前, 右后) */
void Motor_SetAll(int16_t lf, int16_t lr, int16_t rf, int16_t rr);

/* 差速驱动: 左侧两个电机与右侧两个电机分别给速度 */
void Motor_Drive(int16_t left_speed, int16_t right_speed);

/* 全部停止 (H 桥断开, 车轮滑行) */
void Motor_StopAll(void);

/* 全部刹车 (H 桥两端短接, 急停) */
void Motor_BrakeAll(void);

/* 根据当前速度重新装载 PWM (Motor_Set 内部已自动调用) */
void Motor_Update(void);

/* 设置 PWM 频率, 单位 Hz (有效范围约 1Hz ~ 36kHz, 越界自动取边界) */
void Motor_SetPwmFrequency(uint32_t freqHz);

/* 读取当前 PWM 频率 (Hz) */
uint32_t Motor_GetPwmFrequency(void);

/* 读取某电机的目标速度, 用于调试 */
int16_t Motor_GetSpeed(int motor);

/*
 * 紧急停车: 只写寄存器, 不调用标准库, 可安全用于 HardFault。
 * 做法是先关掉定时器输出, 再把方向线全部拉低。
 */
void Motor_EmergencyStop(void);

/*
 * ===== V5 新增 =====
 * 声明"这些方向线脚不要配置成输出, 也不要写它们"(按引脚掩码)。
 *
 * 必须在 Motor_Init() **之前**调用, 因为初始化时才会真正配置 GPIO。
 * 被排除的通道, 其 Motor_SetDirection() / Motor_BrakeAll() 全部变成
 * 对这两根脚的空操作, PWM 通道本身仍然正常工作(可以继续调速)。
 *
 * 典型用法 (V5 两驱 + 两路编码器):
 *   Motor_ExcludeDirPins(GPIO_Pin_0 | GPIO_Pin_1 |   // 左前 -> TIM2 编码器
 *                        GPIO_Pin_6 | GPIO_Pin_7);   // 右后 -> TIM3 编码器
 *
 * 为什么按"引脚掩码"而不是按"通道编号": 判断条件直接对应硬件事实
 * (这两根脚被谁占着), 与通道编号解耦; 将来换通道映射也不需要改判据。
 */
void     Motor_ExcludeDirPins(uint16_t pinMask);

/* 读回当前被排除的引脚掩码, 供断言/串口观察 */
uint16_t Motor_GetExcludedDirPins(void);

/*
 * 查某通道两根方向线的引脚掩码(不依赖初始化, 纯查表)。
 * 供上层在 Motor_Init() 之前拼装"要排除哪些脚"。
 */
uint16_t Motor_GetDirPinMask(int motor);

#endif
