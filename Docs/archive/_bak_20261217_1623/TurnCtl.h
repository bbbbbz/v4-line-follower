#ifndef __TURNCTL_H
#define __TURNCTL_H

#include "stm32f10x.h"

/*
 * =====================================================================
 * TurnCtl —— M4 转弯（V2 四模块重构）
 * 由 PrecisionTurn.c/h (V1) 的 PT_RouteStep 全套平移而来。
 * 职责：接收"转多少度"，闭环转准。包含触发后的前进预留(见下方预进宏)。
 * =====================================================================
 *
 * 状态机：
 *   IDLE → TurnCtl_Request(angle, trigType)
 *     → PRE_ADV: 走速度环直行, 目标同直行(LA_BASE_SPEED) [V1.11 改]
 *         TRIG_RIGHT90: 从触发点起走满 TURN_PRE_ADV_MM
 *         TRIG_DIAG45 : 从触发点起走满 TURN_DIAG45_ADV_MM
 *         TRIG_OTHER  : 先直行到丢线(0灯), 从丢线点起再走 TURN_LOST_ADV_MM
 *         兜底: 超时 1500ms 或超过 200mm 仍未丢线 → 直接进转弯 (flt=9)
 *     → TURNING: PT 闭环(先加速后减速、预测刹车、陀螺判停)
 *     → DONE: RoutePlan_Advance(), 交还电机
 * =====================================================================
 */

/* ---------------- 转弯预进（由 TurnCtl 自己实现） ----------------
 * 2026-12-15 换车几何平移: 传感器到轮轴中心线 旧车 51.5mm -> 新车 142.5mm,
 *   Δ = +91mm。三个"按触发点算"的预进基准统一 +91, 等效旧车相对几何:
 *   TURN_PRE_ADV_MM    90°(TRIG_RIGHT90/TRAPEZOID): 124-30+10=104 (2026-12-16 减3cm后加1cm)
 *   TURN_DIAG45_ADV_MM 45°(TRIG_DIAG45): 15+91=106 (转完线横偏 25.8mm, 同旧车)
 *   TURN_LOST_ADV_MM   丢线触发(TRIG_OTHER): 111-50+22=83 (2026-12-16 先减5cm再加2.2cm)
 *   额外预进(某一段 +33mm)不在这里: V3 起挪进路线表 advAddMm 列
 *   (RoutePlan.h 的 RP_EXTRA_ADV_MM), 由 RoutePlan_CurAdvAddMm() 读。 */
#ifndef TURN_PRE_ADV_MM
#define TURN_PRE_ADV_MM         104     /* 90° 灯型触发预进: 94+10(2026-12-16 加 1cm) */
#endif
#ifndef TURN_DIAG45_ADV_MM
#define TURN_DIAG45_ADV_MM      106     /* 45° 灯型触发预进: 15+91 */
#endif
#ifndef TURN_LOST_ADV_MM
#define TURN_LOST_ADV_MM        83      /* 丢线盲转预进: 61+22(2026-12-16 加 2.2cm) */
#endif
#ifndef TURN_PRE_ADV_TIMEOUT_MS
#define TURN_PRE_ADV_TIMEOUT_MS 1500U   /* 其他触发等丢线超时 */
#endif
#ifndef TURN_PRE_ADV_MAX_MM
#define TURN_PRE_ADV_MAX_MM     200     /* 其他触发超 200mm 仍未丢线兜底 */
#endif

/* 预进末段减速 (2026-12-17 16:15 V1.116 方案B):
 * 预进直行 36 速时, 触发->起转会多走 1~2.5cm (控制/触发固定时间延迟在高速下放大,
 * 加起转前惯性前滑; 18 速时几乎为 0). 预进剩余 <= TURN_PREADV_TAPER_MM 时把速度环
 * 目标从 LA_APPROACH_SPEED(36) 降到 TURN_PREADV_TAPER_SPEED(18), 起转前速度回到旧
 * 18 速水平. 灯型预进(phase1) 与丢线预进(phase2) 都生效; 设 EN=0 一键回退.
 * 60mm 依据: 速度环增量式 PID(KP=2.0/KI=0.35)+机械惯性 tau~50~90ms,
 * 仿真 30mm 只能降到 ~24~26, 50~60mm 才压到 ~18~19. */
#ifndef TURN_PREADV_TAPER_EN
#define TURN_PREADV_TAPER_EN     1
#endif
#ifndef TURN_PREADV_TAPER_MM
#define TURN_PREADV_TAPER_MM     60
#endif
#ifndef TURN_PREADV_TAPER_SPEED
#define TURN_PREADV_TAPER_SPEED  18
#endif

/* ---------------- 转弯闭环参数（由 PrecisionTurn.h 平移, 保留 PT_ 前缀） ---------------- */

/* 几何参数 (2026-12-15 换 N20 电机+小轮后实测):
 *   轮距 152mm: 左轮右胎皮 -> 右轮右胎皮 15.2cm (同宽轮即中心距)
 *   轮周长 141mm: 滚一圈实测 14.1cm (卡尺量直径 4.25cm -> 133.5mm, 取滚动值)
 *   每圈计数 812: 手拧右轮 3 圈 total 177->2614 (差 2437 / 3 = 812.3)
 */
#ifndef PT_TRACK_WIDTH_MM
#define PT_TRACK_WIDTH_MM    152.0f
#endif
#ifndef PT_WHEEL_CIRC_MM
#define PT_WHEEL_CIRC_MM     141.0f
#endif
#ifndef PT_COUNTS_PER_REV
#define PT_COUNTS_PER_REV    812.0f
#endif
#define PT_MM_PER_COUNT      (PT_WHEEL_CIRC_MM / PT_COUNTS_PER_REV)

/* 时间基准 */
#ifndef PT_PERIOD_MS
#define PT_PERIOD_MS         10U
#endif
#define PT_DT_S              ((float)PT_PERIOD_MS / 1000.0f)
#ifndef PT_REPORT_MS
#define PT_REPORT_MS         50U
#endif

/* 外环梯形规划 */
#ifndef PT_ERR_FAST_DEG
#define PT_ERR_FAST_DEG      35.0f
#endif
#ifndef PT_ERR_SLOW_DEG
#define PT_ERR_SLOW_DEG      12.0f
#endif

/* 预测刹车 */
#ifndef PT_BRAKE_BASE_DEG
#define PT_BRAKE_BASE_DEG    1.0f
#endif
#ifndef PT_BRAKE_DECEL_DPS2
#define PT_BRAKE_DECEL_DPS2  850.0f
#endif
#ifndef PT_BRAKE_PRED_A_FACTOR
#define PT_BRAKE_PRED_A_FACTOR 0.85f
#endif
#ifndef PT_BRAKE_COAST_MAX_DEG
#define PT_BRAKE_COAST_MAX_DEG 60.0f
#endif
#ifndef PT_BRAKE_STOP_GYRO_LSB
#define PT_BRAKE_STOP_GYRO_LSB  100
#endif
#ifndef PT_BRAKE_STILL_CONFIRM
#define PT_BRAKE_STILL_CONFIRM  2U
#endif
#ifndef PT_FINE_TRIM_MAX_DEG
#define PT_FINE_TRIM_MAX_DEG    12.0f
#endif
#ifndef PT_BRAKE_A_LEARN_EN
#define PT_BRAKE_A_LEARN_EN  1
#endif
#ifndef PT_BRAKE_A_MIN
#define PT_BRAKE_A_MIN       450.0f
#endif
#ifndef PT_BRAKE_A_MAX
#define PT_BRAKE_A_MAX       2400.0f
#endif
#ifndef PT_BRAKE_A_EMA
#define PT_BRAKE_A_EMA       0.35f
#endif
#ifndef PT_BRAKE_STOP_DPS
#define PT_BRAKE_STOP_DPS    8.0f
#endif
#ifndef PT_BRAKE_MAX_MS
#define PT_BRAKE_MAX_MS      500U
#endif
#ifndef PT_FINE_TRIM_DEG
#define PT_FINE_TRIM_DEG     1.5f
#endif
#ifndef PT_OMEGA_FINE_DPS
#define PT_OMEGA_FINE_DPS    33.0f   /* V1.116 16:05: 22->33 (转弯角速度 x1.5) */
#endif
#ifndef PT_OMEGA_MAX_DPS
#define PT_OMEGA_MAX_DPS     197.0f   /* V1.116 16:05: 131->197 (转弯角速度 x1.5 试试) */
#endif
#ifndef PT_OMEGA_SLOW_DPS
#define PT_OMEGA_SLOW_DPS    68.0f    /* V1.116 16:05: 45->68 (x1.5) */
#endif
#ifndef PT_OMEGA_CREEP_DPS
#define PT_OMEGA_CREEP_DPS   68.0f    /* V1.116 16:05: 45->68 (x1.5) */
#endif
#ifndef PT_OMEGA_SLEW_DPS_S
#define PT_OMEGA_SLEW_DPS_S  2400.0f  /* V1.116 16:05: 1600->2400 (随峰值 x1.5, 加速时间不变) */
#endif
#ifndef PT_ACCEL_KICK_DPS
#define PT_ACCEL_KICK_DPS    100.0f
#endif

/* 内环速度环 */
#ifndef PT_VEL_KP
#define PT_VEL_KP            0.100f
#endif
#ifndef PT_VEL_KI
#define PT_VEL_KI            0.250f
#endif
#ifndef PT_VEL_I_LIMIT
#define PT_VEL_I_LIMIT       40.0f
#endif
#ifndef PT_PI_LIMIT
#define PT_PI_LIMIT          45.0f
#endif
#ifndef PT_PI_LIMIT_NEG
#define PT_PI_LIMIT_NEG      (-70.0f)
#endif
#ifndef PT_PWM_MAX
#define PT_PWM_MAX           100.0f
#endif
#ifndef PT_PWM_DEADBAND
#define PT_PWM_DEADBAND      42.0f
#endif
#ifndef PT_VEL_FF_GAIN
#define PT_VEL_FF_GAIN       0.045f
#endif

/* 超时 */
#ifndef PT_ROUTE_TIMEOUT_MS
#define PT_ROUTE_TIMEOUT_MS  4000U
#endif

/* PI 结构体 */
typedef struct {
    float kp;
    float ki;
    float kd;
    float integral;
    float prevErr;
    float outMin;
    float outMax;
} TC_PID_t;

/* 转弯状态 */
typedef enum {
    TC_IDLE    = 0,
    TC_ACCEL   = 1,
    TC_DECEL   = 2,
    TC_CREEP   = 3,
    TC_BRAKE   = 4,
    TC_DONE    = 5,
    TC_ABORT   = 6,
    TC_PREADV  = 7
} TC_State_t;

/* ---------------- API ---------------- */
void     TurnCtl_Init(void);
uint8_t  TurnCtl_Request(int32_t angleX10, uint8_t trigType); /* 只允许触发模块调用 */
void     TurnCtl_Task(void);          /* main 每拍调, 内部含 33mm 预进与 PT 闭环 */
uint8_t  TurnCtl_OwnsMotor(void);
/* 1 = 正在闭环转中(阶段3); 预进阶段(1/2)返回 0, 此时速度环不挂起, 与直行共用 */
uint8_t  TurnCtl_IsTurning(void);
uint8_t  TurnCtl_IsDone(void);
int32_t  TurnCtl_GetRemainX10(void);
uint8_t  TurnCtl_GetPhase(void);      /* 0闲 1预进 2等丢线 3转中 */
void     TurnCtl_Abort(void);

/* ---- 日志观测 getter（TC_x10 字段，不参与控制） ---- */
uint8_t  TurnCtl_GetState(void);      /* TC_State_t: 1加速 2减速 3爬行 4刹车 ... */
int32_t  TurnCtl_GetOmegaDesX10(void);/* 期望角速度 0.1度/秒 */
int32_t  TurnCtl_GetOmegaActX10(void);/* 实际角速度 0.1度/秒 */
uint8_t  TurnCtl_GetFinePass(void);   /* 残差补位次数 0~2 */

#endif /* __TURNCTL_H */
