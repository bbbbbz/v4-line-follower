#ifndef __LINEALIGN_H
#define __LINEALIGN_H

#include "stm32f10x.h"

/*
 * =====================================================================
 * LineAlign —— M2 直线纠偏（V2 四模块重构）
 * 由 LineFollower.c/h (V1) 的 PID/阻尼/门控部分平移而来。
 * 职责：只在直线上让车居中。**没有任何转弯、找线、盲走、桥接能力。**
 * =====================================================================
 *
 * 每拍规则（n = 灯数）：
 *   1 或 2 灯：误差权重 -7..+7 → PID → 陀螺阻尼 → slew 限斜率 → Drive_Arc
 *   0 灯     ：steer=0 直行（保护段内；窗口内 0 灯归触发模块，本函数不被调用）
 *   ≥3 灯    ：保护段内 steer=0 直行；窗口内由触发接管，本函数不被调用
 *
 * 保留并整体搬入：
 *   - PID 与 slew 限斜率
 *   - 陀螺阻尼全套（用户明确要求一定要有）
 *   - 早闸门语义（0 灯或 ≥3 灯 steer=0，清 appliedSteer/lastSteer）
 *   - 基速 base = 72
 *   - 楔形保留但默认关（LA_WEDGE_EN=0）
 * =====================================================================
 */

/* ---------------- 总开关 / 基速 ---------------- */
#ifndef LA_BASE_SPEED
#define LA_BASE_SPEED           36      /* 直道基础速度 (0~100): 2026-12-17 V1.116 全局降半 72->36 (72=59计数≈1.0m/s; 36≈0.5m/s) */
#endif
#ifndef LA_SPEED_REF
#define LA_SPEED_REF            60
#endif

/* ---------------- 进弯前减速 (2026-12-17 V1.115) ----------------
 * 段尾触发窗口前 LA_APPROACH_SLOW_MM 内, 把最终交给 Drive_Arc 的基速
 * 从 LA_BASE_SPEED 线性降到 LA_APPROACH_SPEED, 进窗口后保持低值直到
 * 触发/转弯; 预进段 TurnCtl 也用同一个 LA_APPROACH_SPEED(恒定 36)。
 * 只压 driveBase, 不动 steer cap/阻尼/slew 用的 base。
 * 末段(转角=0)不减速; 设 LA_APPROACH_SLOW_EN=0 一键回退。 */
#ifndef LA_APPROACH_SLOW_EN
#define LA_APPROACH_SLOW_EN     1
#endif
#ifndef LA_APPROACH_SLOW_MM
#define LA_APPROACH_SLOW_MM     250     /* 段尾减速斜坡长度(到窗口起点为止), 2026-12-17 150->250 */
#endif
#ifndef LA_APPROACH_SPEED
#define LA_APPROACH_SPEED       36      /* 进弯/预进速度: 16:05 18->36 (= 直行基速, 暂不减速; 预进/窗口内恒 36) */
#endif

/* ---------------- 保向段(0灯)航向保持 (2026-12-17 V1.115) ----------------
 * 起步过线后/丢了线还看不见时走 LAGATE(steer=0 直行), 车头会保持它当时的偏角。
 * 这里在 0 灯帧用陀螺 yaw 把车头锁回"刚丢线那一刻"的航向:
 *   steer = -KP * (yaw - yaw0), 限幅 ±min(MAX, base*REL%)。
 * 只作用于 n==0(0灯) 帧; 多灯(n>2) 仍是 steer=0。
 * 关掉: LA_LOST_HS_EN=0。 */
#ifndef LA_LOST_HS_EN
#define LA_LOST_HS_EN           1
#endif
#ifndef LA_LOST_HS_KP_X10
#define LA_LOST_HS_KP_X10       15     /* 1.5 %/deg: 15/100 每 0.1° */
#endif
#ifndef LA_LOST_HS_STEER_MAX
#define LA_LOST_HS_STEER_MAX    6      /* steer 绝对上限 (%): V1.116 10->6 随基速同比例(10/72≈14% -> 6/36≈17%) */
#endif
#ifndef LA_LOST_HS_REL_PCT
#define LA_LOST_HS_REL_PCT      50     /* 相对基速上限: base*50% */
#endif
#ifndef LA_LOST_HS_DB_X10
#define LA_LOST_HS_DB_X10       5      /* 航向死区 0.5° */
#endif

/* ---------------- PID 参数 ---------------- */
#define LA_ERROR_MAX            7.0f
#define LA_KP                   2.5f
#define LA_KI                   0.0f
#define LA_KD                   3.5f
#define LA_KNP                  0.8f
#ifndef LA_SLOWDOWN
#define LA_SLOWDOWN             ((int)((LA_BASE_SPEED) * 26 / 100))
#endif
#define LA_INTEGRAL_GATE        3.0f
#define LA_INTEGRAL_LIMIT       30.0f

/* ---------------- 边缘灯误差裁剪（2026-12-09 从 V1 平移，放宽到 1~2 灯） ----------------
 * err=±6/±7 是"灯号"不是毫米。KNP 平方项 err=7 单独贡献 1.4*49=68.6,
 * edge 灯直接把 steer 顶满舵 -> 甩尾。这里在 1 灯或 2 灯帧把送进 PID 的
 * 误差先限到 ±LA_TWO_LAMP_ERR_CLIP。只改 PID 输入: 降速/阻尼/串口 err=
 * 仍用原始 error。EN=0 即关, 回到 V1 重构前的满舵行为。
 * se= 观测: 本帧限幅值 (未裁=70, 裁了=35), 日志可见裁剪是否介入。 */
#ifndef LA_TWO_LAMP_ERR_CLIP_EN
#define LA_TWO_LAMP_ERR_CLIP_EN  0   /* 2026-12-12 实车试验: 关闭边缘灯裁剪, 观察满舵纠偏效果 */
#endif
#ifndef LA_TWO_LAMP_ERR_CLIP
#define LA_TWO_LAMP_ERR_CLIP     3.5f
#endif

/* ---------------- 转向限幅 / slew ---------------- */
#ifndef LA_STEER_SLEW_PER_TICK
#define LA_STEER_SLEW_PER_TICK  10.0f
#endif
#ifndef LA_STEER_RATIO
#define LA_STEER_RATIO          1.0f
#endif
#ifndef LA_STEER_ABS_MIN
#define LA_STEER_ABS_MIN        15.0f
#endif
#define LA_SNAP_ERR             1.5f

/* ---------------- 宽压线抑制转向 ---------------- */
#ifndef LA_WIDE_MASK_COUNT
#define LA_WIDE_MASK_COUNT      4U
#endif

/* ---------------- 全局纠偏门控 ---------------- */
#ifndef LA_GLOBAL_LAMP_GATE
#define LA_GLOBAL_LAMP_GATE     1U
#endif
#ifndef LA_GATE_LAMP_MAX
#define LA_GATE_LAMP_MAX        2U      /* 亮灯数 > 2 => steer=0 直行 */
#endif

/* ---------------- 陀螺阻尼全套（必留） ----------------
 * V3 净身: LA_PLAIN_GYRO_DAMP_EN 已删除 —— 它的两个分支代码逐字相同(恒生效),
 * 开关是纯噪音。阻尼只在陀螺在线时启用, 这条写死在 LineAlign.c 里。 */
#ifndef LA_GYRO_DAMP
#define LA_GYRO_DAMP            0.5f
#endif
#ifndef LA_GYRO_DAMP_MAX
#define LA_GYRO_DAMP_MAX        12.0f
#endif
/* 回中阶段阻尼放大倍数（提前收手, 防直线纠偏过冲长波浪; 2026-12-11） */
#ifndef LA_RETURN_DAMP_GAIN
#define LA_RETURN_DAMP_GAIN     2.5f
#endif
#ifndef LA_GYRO_DAMP_ERR_SCALE_EN
#define LA_GYRO_DAMP_ERR_SCALE_EN   1
#endif
#ifndef LA_DAMP_ERR_FULL
#define LA_DAMP_ERR_FULL        3.0f
#endif
#ifndef LA_DAMP_ERR_MIN
#define LA_DAMP_ERR_MIN         0.15f
#endif
#ifndef LA_TWO_LAMP_DAMP_EN
#define LA_TWO_LAMP_DAMP_EN     1
#endif
#ifndef LA_TWO_LAMP_DAMP_GAIN
#define LA_TWO_LAMP_DAMP_GAIN   1.0f
#endif
/* ---------------- 偏1灯楔形柔化（V2.21：从 V2.2 12:05 能跑版摘出，只偏1灯走） ----------------
 * 场景：转弯交接后车身歪、只剩偏1灯（|err|=2，n=1/2）→ 画一条平滑弧线把车带回中线，
 * 到中线时车头与线平行，之后才交回 PID。偏多灯(|err|>2) 完全不走这里，保持 V2.115 原 PID。
 * 阶段由本段里程算：IDLE=0 / RAMP_IN=1 / CRUISE=2 / BACK=3。
 * 楔形接管期间固定基速、直接 Drive_Arc 返回，不走 PID / 阻尼 / 提速。
 * 退出后余韵把 errCtrl 压在 POST_ERR_CLIP 内，防止立刻大舵。
 */
#ifndef LA_WEDGE_EN
#define LA_WEDGE_EN             1       /* V2.21: 启用，但只放偏1灯 */
#endif
#ifndef LA_WEDGE_ERR_TRIG
#define LA_WEDGE_ERR_TRIG       2.0f    /* 进入下限：|err| 达到 2(偏1灯) 才接管 */
#endif
#ifndef LA_WEDGE_ERR_MAX
#define LA_WEDGE_ERR_MAX        2.0f    /* V2.21 新增上限：|err|>2(偏多灯) 不接管, 交回原 PID */
#endif
#ifndef LA_WEDGE_ERR_FULL
#define LA_WEDGE_ERR_FULL       2.0f    /* 收角满量程: err=±2 拿满 12° (22:39 实车验证) */
#endif
#ifndef LA_WEDGE_DEG_X10
#define LA_WEDGE_DEG_X10        120     /* 目标角 12.0°（0.1° 单位） */
#endif
#ifndef LA_WEDGE_RAMP_MM
#define LA_WEDGE_RAMP_MM        20      /* 梯形段①抬升里程 */
#endif
#ifndef LA_WEDGE_CRUISE_MM
#define LA_WEDGE_CRUISE_MM      80      /* 梯形段②斜行里程（固定, 偏1灯基准） */
#endif
#ifndef LA_WEDGE_BACK_MM
#define LA_WEDGE_BACK_MM        30      /* 梯形段③收回里程 */
#endif
#ifndef LA_WEDGE_HEAD_KP
#define LA_WEDGE_HEAD_KP        220     /* 航向误差比例（÷100 后使用） */
#endif
#ifndef LA_WEDGE_RATE_KD
#define LA_WEDGE_RATE_KD        5       /* 角速度阻尼（÷100 后使用） */
#endif
#ifndef LA_WEDGE_STEER_MAX
#define LA_WEDGE_STEER_MAX      11      /* 舵量上限: V1.116 22->11 随基速同比例(原来19%/70≈31%, 现11/35≈31%) */
#endif
#ifndef LA_WEDGE_BASE_SPEED
#define LA_WEDGE_BASE_SPEED     35      /* 楔形期间固定基速: V1.116 70->35 跟随基速 */
#endif
#ifndef LA_WEDGE_TIMEOUT_MS
#define LA_WEDGE_TIMEOUT_MS     3200U   /* 总超时兜底 */
#endif
#ifndef LA_WEDGE_CTRL_LOST_MS
#define LA_WEDGE_CTRL_LOST_MS   40U     /* 两次调用间隔 >40ms => 控制权丢过, 退出重取航向 */
#endif
#ifndef LA_WEDGE_SEG_BACK_MM
#define LA_WEDGE_SEG_BACK_MM    20U     /* 段切换里程回退容差 */
#endif
#ifndef LA_WEDGE_POST_MS
#define LA_WEDGE_POST_MS        267U    /* 退出后余韵时长 */
#endif
#ifndef LA_WEDGE_POST_ERR_CLIP
#define LA_WEDGE_POST_ERR_CLIP  1.5f    /* 余韵期 errCtrl 上限 */
#endif

#define LA_WEDGE_IDLE           0U
#define LA_WEDGE_RAMP_IN        1U
#define LA_WEDGE_CRUISE         2U
#define LA_WEDGE_BACK           3U

/* 楔形退出原因（日志观测 wr=） */
#define LA_WX_NONE              0U
#define LA_WX_LAMP              1U
#define LA_WX_IMU               2U
#define LA_WX_TIMEOUT           3U
#define LA_WX_CROSS             4U
#define LA_WX_DIST              5U
#define LA_WX_CTRL              6U
#define LA_WX_SEG               7U

/* ---------------- API ---------------- */
void     LineAlign_Init(void);
void     LineAlign_Reset(void);
void     LineAlign_Update(uint8_t mask);   /* 输出 Drive_Arc */
int8_t   LineAlign_GetError(void);
int16_t  LineAlign_GetSteerX10(void);
int16_t  LineAlign_GetBaseSpeed(void);
int16_t  LineAlign_GetClipLimitX10(void);  /* se=: 本帧误差限幅值, 未裁=70 */

/* V2.21 偏1灯楔形观测（日志 wp/wx/wo/wt/wr/by/dy/gy），关闭时返回 0 */
int16_t  LineAlign_GetWedgePhase(void);
int16_t  LineAlign_GetWedgeCruiseMm(void);
int16_t  LineAlign_GetWedgeOffX10(void);
int16_t  LineAlign_GetWedgeTargetDX10(void);
int16_t  LineAlign_GetWedgeExitReason(void);
int32_t  LineAlign_GetWedgeBaseYawX10(void);
int32_t  LineAlign_GetWedgeDYawX10(void);
int32_t  LineAlign_GetWedgeGyroRaw(void);

#endif /* __LINEALIGN_H */
