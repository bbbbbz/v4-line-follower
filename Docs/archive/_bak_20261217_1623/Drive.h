#ifndef __DRIVE_H
#define __DRIVE_H

#include "stm32f10x.h"
#include "Motor.h"

/*
 * 两驱运动层 (2WD differential drive, 前万向轮)
 * =================================================================
 * 为什么要有这一层:
 *
 *   V3 是四驱"滑移转向"(skid steer): 四个轮子都是驱动轮, 车想转弯时
 *   必须让轮子横向刮地才能转过去。V4 把前面两个轮子换成**万向轮**,
 *   只留后面两个轮子驱动, 于是整车变成一个标准的"差速驱动 + 被动脚轮"
 *   模型 —— 转向中心从**底盘几何中心**挪到了**后轴中点**。
 *
 *   这个变化不是"少两个轮子"这么简单, 它带来三条必须落到代码里的结论:
 *
 *   1) 原地转向变成"真的可行", 而且不打滑。
 *      四驱滑移转向原地转 90 度时, 四个轮子都在横向刮地, 阻力大、掉速
 *      严重、还常常转不到位; 两驱时后轮一正一反, 万向轮被动跟随,
 *      整车绕后轴中点纯转动, 阻力只有轴承摩擦力。
 *      ==> 这就是 V4 敢用"定点转向"处理直角弯的物理前提。
 *      (见 Hardware/CornerTurn.c)
 *
 *   2) 横向纠偏的"力臂"变长了。
 *      传感器排在前端, 距后轴 A 毫米; V3 里它距转向中心只有 (A - B) 毫米,
 *      B 是后轴到底盘中心的距离。同样的差速指令, 现在传感器处的横向
 *      速度约为原来的 A/(A-B) 倍, 所以闭环**等效增益变大**。
 *      ==> V4 的 PID 初值沿用 V3 数值作为起点, 但**必须在实车上微调**,
 *          推导与调参方法见 Docs/设计契约_2WD_v4.md §5 与
 *          Docs/参数待测清单_TBD.md 的 TBD-01。
 *
 *   3) 低速死区由速度闭环自动克服 (V1.11 已删除开环死区补偿 DRV_DEADBAND)。
 *
 * 本层**只管"两个轮子各转多快"**, 不做任何循迹判断, 也不碰传感器。
 * 一切"往哪边走"的决策在 LineFollower / CornerTurn 里。
 * =================================================================
 *
 * 通道映射 (与 V3 接线完全一致, 一根线都不用动):
 *
 *   V3 四驱的四个 H 桥通道:  左前 PB6/PA0/PA1 · 左后 PB7/PA2/PA3
 *                            右前 PB8/PA4/PA5 · 右后 PB9/PA6/PA7
 *
 *   V4 两驱默认占用**后轮的两个通道**:
 *        左驱动轮 = MOTOR_LEFT_REAR   (PB7 / PA2 / PA3)
 *        右驱动轮 = MOTOR_RIGHT_REAR  (PB9 / PA6 / PA7)
 *
 *   前轮两个通道(左前/右前)不再驱动任何电机, 保持 0 输出。
 *   若实车把驱动电机装在了"前"的位置(例如底盘反过来装), 只改下面两个
 *   宏即可, 别的代码一行都不用动:
 *        -DDRV_CH_LEFT=MOTOR_LEFT_FRONT -DDRV_CH_RIGHT=MOTOR_RIGHT_FRONT
 *
 *   注意: 本层调用的 Motor_SetAll() 会一次性写四个通道, 但"非驱动"的两个
 *   通道恒为 0(滑行)。所以哪怕只焊了一块 L298N、只接了后轮两个电机,
 *   另外两个通道对应的引脚空着也完全没问题。
 */

/* ---------------- 驱动轮通道 ---------------- */

/*
 * ===== V5 变更: 右驱动轮从"右后"改到"右前"通道 (2026-11-04) =====
 *
 * 为什么必须换: V5 要接两路硬件正交编码器, 而 C8T6 上可用、且引脚空着的
 * 定时器通道只有 TIM2_CH1/CH2 (PA0/PA1) 与 TIM3_CH1/CH2 (PA6/PA7)。
 *
 *   PA0/PA1 在 V4 是"左前"方向线 —— V5 两驱本来就不用前轮, 白送。
 *   PA6/PA7 在 V4 是"右后"方向线 —— 正好是 V5 的右驱动轮, 必须让出。
 *
 * 让出之后右驱动轮搬到哪里: 搬到 V4 里空着的"右前"通道
 * (PB8 PWM / PA4 IN1 / PA5 IN2)。这三根脚在 Motor.c 的引脚表里
 * 现成存在, 所以**一行引脚表都不用改**, 只改这两个宏。
 *
 * 接线对照(详见 Docs/接线表_v5.md):
 *   左驱动轮: PB7 PWM / PA2 IN1 / PA3 IN2   (不变)
 *   右驱动轮: PB8 PWM / PA4 IN1 / PA5 IN2   (原为 PB9/PA6/PA7)
 */

#ifndef DRV_CH_LEFT
#define DRV_CH_LEFT     MOTOR_LEFT_REAR      /* 左驱动轮: PB7 PWM / PA2 IN1 / PA3 IN2 */
#endif
#ifndef DRV_CH_RIGHT
/*
 * 2026-11-08: MOTOR_RIGHT_FRONT(PB8) -> MOTOR_RIGHT_REAR(PB9)。
 *
 * 原因: 实车右轮不转, 量到 ENB(PB9)=0.03V 而 IN3/IN4 正常。
 * 根因不是硬件: v5 基线把右驱动轮映射在 RIGHT_FRONT(PB8 PWM / PA4 IN / PA5 IN),
 * 而实车接线一直沿 v4p5 的 RIGHT_REAR(PB9 PWM / PA4 IN / PA5 IN) ——
 * IN 恰好同为 PA4/PA5 所以方向线量着"正常", PWM 却从没人驱动的 PB8 出,
 * 插在 PB9 上的 ENB 自然恒 0。两个版本映射差异 + 接线未跟随 = 右轮死。
 * 现改回与实车一致的 RIGHT_REAR(PB9), 与 v4p5 完全对齐。
 */
/*
 * 2026-11-08 最终修正(右轮不转的根因):
 *   TIM4 的 PWM 脚硬件固定: CH1=PB6 CH2=PB7 CH3=PB8 CH4=PB9;
 *   Motor_Update() 按通道号写 CCR(CCR4 <- RIGHT_REAR)。
 *   实车 ENB 接在 PB9(=CH4), 所以右驱动轮**必须**走 RIGHT_REAR 通道,
 *   否则 CCR4 恒 0 -> ENB 无 PWM -> 右轮死。
 *   方向线则由 Motor.c 的通道表把 RR 的 IN 指向 PA4/PA5(不是 PA6/PA7,
 *   那两个脚已让给 TIM3 右编码器)。
 *   => 右驱动轮: PB9 PWM / PA4 IN3 / PA5 IN4  (与实车接线完全一致)
 */
#define DRV_CH_RIGHT    MOTOR_RIGHT_REAR     /* 右驱动轮: PB9 PWM / PA4 IN3 / PA5 IN4 */
#endif

/* 编译期约束: 左右驱动轮不能是同一个通道, 否则两驱退化成"单轮单侧驱动" */
typedef char Drive_ChannelCheck[(DRV_CH_LEFT != DRV_CH_RIGHT) ? 1 : -1];

/* ---------------- 速度与死区 ---------------- */

/* 与 Motor 层的 -100 ~ +100 一致, 正 = 前进, 负 = 反转 */
#define DRV_SPEED_MAX       100
#define DRV_SPEED_MIN       (-100)

/* 死区补偿 DRV_DEADBAND 已于 V1.11 删除 (速度环闭环下是死代码)。 */

/* ---------------- 运行模式 (仅用于观测/断言, 不参与控制) ---------------- */

#define DRV_MODE_STOP       0   /* 滑行停车: 方向线全低, 占空比 0 */
#define DRV_MODE_WHEEL      1   /* 直接给左右轮速度 (Drive_SetWheel) */
#define DRV_MODE_PIVOT      2   /* 原地转向: 左右轮反向 (Drive_Pivot) */
#define DRV_MODE_BRAKE      3   /* 刹车: H 桥两端短接 (Drive_Brake) */

/*
 * ---------------- 日志观测：本拍谁真正写了电机 (ctl=) ----------------
 * 与 V1 的 Drive_NoteSource 同一套机制。仅观测，不参与任何控制。
 * 每控制拍开头 Drive_BeginTick() 清成 NONE，谁写电机就调 NoteSource 标自己。
 * 这样状态行的 ctl= 回答"这一拍真正把 PWM 送出去的是谁"，区别于仲裁器的 owns=
 * （owns 是"授权谁控"，ctl 是"实际谁写"，两者在 TurnCtl 预进/刹车等分叉会不同）。
 */
#define DRV_SRC_NONE      0U   /* 本拍无人写电机（或尚未标） */
#define DRV_SRC_STOP      1U   /* Drive_Stop（待机/停车） */
#define DRV_SRC_PID       2U   /* LineAlign 主 PID 纠偏（Drive_Arc(base,steer)） */
#define DRV_SRC_LAGATE    3U   /* LineAlign 全局早闸门：0灯/>2灯 -> steer=0 直行 */
#define DRV_SRC_DASH      4U   /* PatternTrigger 起点撞线直行 */
#define DRV_SRC_TCPREADV  5U   /* TurnCtl 预进直行（33mm/15mm，两轮等占空比） */
#define DRV_SRC_TCTURN    6U   /* TurnCtl PT 闭环转中 */
#define DRV_SRC_TCBRAKE   7U   /* TurnCtl 刹车判停 */
#define DRV_SRC_SL        8U   /* 速度环接管（台架/手动） */

/* ---------------- API ---------------- */

/*
 * 初始化: 初始化 Motor 层(含 TIM4 四路 PWM), 并把两个驱动轮置 0。
 * 必须在 LineFollower_Init() 之前调用(或者由它在内部调用, 见 LineFollower.c)。
 * 重复调用是安全的(幂等)。
 */
void Drive_Init(void);

/*
 * 直接给左右驱动轮速度, 单位 -100 ~ +100。
 * 内部顺序: 限幅 -> 死区补偿 -> 写 Motor(非驱动通道恒 0)。
 * 本函数不改变"谁是被动轮"的事实 —— 万向轮不需要任何指令。
 */
void Drive_SetWheel(int16_t left, int16_t right);

/*
 * 圆弧前进: left = base + steer, right = base - steer, 再各自限幅。
 * 用浮点入参是为了让调用者不必先把 base/steer 取整(取整会在两个整数之间
 * 反复跳 1, 被 D 项放大成可听见的"咔哒"抖动)。
 *
 * 语义: steer > 0 => 右轮慢、左轮快 => 右转。
 */
void Drive_Arc(float base, float steer);

/*
 * 原地转向: dir > 0 顺时针(右转) -> 左轮正转、右轮反转;
 *           dir < 0 逆时针(左转) -> 左轮反转、右轮正转;
 *           dir == 0 等价于 Drive_Stop()。
 * magnitude 是转速幅值(会被限幅与死区补偿), 通常传 30~70。
 *
 * 为什么两驱能这么做: 见文件头第 1 条。四驱滑移转向做同样动作会刮胎、
 * 掉速、甚至因为四个轮子互相别住而卡死, 两驱不会。
 */
void Drive_Pivot(int8_t dir, int16_t magnitude);

/* 滑行停车(H 桥断开): 用于正常停车、等待、以及定点转向后的"停顿" */
void Drive_Stop(void);

/* 刹车(H 桥两端短接): 只在急停/异常路径用, 频繁使用会让电机发热 */
void Drive_Brake(void);

/* 最近一次真正写下去的左/右轮速度(已含死区补偿与限幅), 供串口与断言观察 */
int16_t Drive_GetLeft(void);
int16_t Drive_GetRight(void);

/* 当前模式, 取值 DRV_MODE_xxx */
uint8_t Drive_GetMode(void);

/* ---- 日志观测 API（只写静态标记，不碰电机/控制） ---- */
void        Drive_BeginTick(void);          /* 每控制拍开头清 ctl=NONE */
void        Drive_NoteSource(uint8_t src);  /* 写电机方标自己，取 DRV_SRC_* */
uint8_t     Drive_GetSource(void);          /* 读本拍来源 */
const char *Drive_GetSourceStr(void);       /* 来源短名，供状态行打印 */

#endif
