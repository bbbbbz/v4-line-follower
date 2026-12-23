#ifndef __PATTERNTRIGGER_H
#define __PATTERNTRIGGER_H

#include "stm32f10x.h"

/*
 * =====================================================================
 * PatternTrigger —— M3 灯型触发 + 起点撞线（V2 四模块重构）
 * 由 Grid9.c (V1) 的 TG_* 与 Grid9_DashFromStart_Tick() 平移而来。
 * 职责：认灯型、做三帧确认、和路线表核对角度，然后**只发指令**，不碰电机。
 * =====================================================================
 *
 * 两类触发：
 *   TRIG_RIGHT90  中间两灯亮 + 同一侧还有灯亮（TG_RIGHT/TG_VERTEX 简化），
 *                 且下一节点角度绝对值 = 900（直角弯）
 *   TRIG_OTHER    窗口内 ≥3 灯异常灯型，或窗口内 0 灯（丢线）；角度由表给
 *
 * 三帧确认：TG_HOLD_FRAMES = 3（15ms），防单拍毛刺。
 * =====================================================================
 */

/* ---------------- 触发类型 ---------------- */
#define TRIG_NONE       0U
#define TRIG_RIGHT90    1U
#define TRIG_OTHER      2U
#define TRIG_DIAG45     3U   /* 出盒45°段: S5S6(0x30,正向)/S3S4(0x0C,镜像) 两灯 或 任意三灯 触发 */
#define TRIG_POINT      4U   /* 定点兜底: 走满33mm预进立即转, 不等丢线(出盒两段用) */
#define TRIG_TRAPEZOID  5U   /* V2.1 梯形路口全亮灯型(九宫格): 与直角灯型一样预进33mm再转 */

/* V2.1 说明: 宽容模式已按用户要求完全删除, 九宫格段严格按灯型判定。 */

/* ---------------- 45° 灯型触发参数（2026-12-09; 2026-12-11 镜像适配） ----------------
 * 仅出盒 45°(段0) 用本判据, 以段号识别, 不再核 turnX10==450 —— 镜像后该角
 * 变成 -450 会让专用分支整个跳过; 镜像后的角度由 PeekTurnX10 统一取反。
 *   - S5+S6 (0x30 = 00110000): 正向出盒 45° 现场灯型
 *   - S3+S4 (0x0C = 00001100): 2026-12-11 补的镜像位型(左右对称过去)
 *   - 三灯 (n==3): 通用判据, 不认具体位置(实测正向为 S5S6S7), 镜像不变
 * 丢线/1灯/四灯以上仍不触发, 交给 WindowHiMm 里程兜底。
 * 掩码位序 bit0=S1 ... bit7=S8, S5=bit4, S6=bit5 -> 0x30; S3=bit2, S4=bit3 -> 0x0C。 */
#ifndef DIAG45_MASK
#define DIAG45_MASK      0x30U   /* 00110000: S5+S6 (正向); 镜像位型 0x0C 在 PatternTrigger.c 判 */
#endif
#ifndef DIAG45_ALLOW_3LAMP
#define DIAG45_ALLOW_3LAMP  1U   /* 1=45°段也认任意三灯(进九宫格用) */
#endif

/* ---------------- 三帧确认 ---------------- */
#ifndef TG_HOLD_FRAMES
#define TG_HOLD_FRAMES  3U      /* 连续确认帧(5ms/帧) */
#endif

/* ---------------- 起点撞线参数 ---------------- */
#ifndef START_PWM
#define START_PWM        15      /* 起步初速: 2026-12-17 V1.115 72->36->15, 从 15 缓升到 START_RAMP_PWM */
#endif
#ifndef START_RAMP_PWM
#define START_RAMP_PWM   36      /* 起步缓加速终点 (= 直道基速 LA_BASE_SPEED, V1.116 72->36) */
#endif
#ifndef START_RAMP_MS
#define START_RAMP_MS    400U    /* 起步缓加速时长 ms */
#endif
#ifndef START_CROSS_MM
#define START_CROSS_MM   100U    /* 2026-12-17 V1.116: 全压线后继续直冲的固定里程(mm), 按里程计, 不再按时间.
                                  * 历史: V1 起一直是 START_CROSS_MS=200ms 时间版(速度72时≈140~180mm);
                                  *   V1.116 基速减半后把 200ms 改成 400ms, 实测 36 速下冲了 186~203mm
                                  *   (电机死区使低速并不正好半速), 起跑原点前移约60mm, seg0 三灯事件被推到
                                  *   触发窗(420mm)之前 -> 4/4 走兜底.
                                  *   100mm: 实测三灯落在 sd≈440~450, 正好在 seg0 窗 420~550 内. */
#endif
#ifndef START_CROSS_TIMEOUT_MS
#define START_CROSS_TIMEOUT_MS 2000U  /* 压线后按里程冲段的超时兜底(编码器不健康时防卡死) */
#endif
#ifndef START_TIMEOUT_MS
#define START_TIMEOUT_MS 12000U
#endif

/* ---------------- 起步航向保持（2026-12-17 V1.115） ----------------
 * 起步 dash 段用陀螺 yaw 做小幅差速修正, 把车头锁在起步瞬间的航向:
 *   steer = -KP * (yaw - yaw0), 限幅 ±min(MAX, base*REL%)。
 * 符号: yaw 负=车头往左偏 -> steer 正=右轮慢左轮快 -> 往右拉回。
 * 输出走 Drive_Arc(base, steer), 两轮不再等占空比。
 * 关掉: DASH_HS_EN=0, 回到两轮等占空比直行。 */
#ifndef DASH_HS_EN
#define DASH_HS_EN       1
#endif
#ifndef DASH_HS_KP_X10
#define DASH_HS_KP_X10   15     /* 比例: 15/100 = 0.15 % steer 每 0.1° = 1.5%/deg */
#endif
#ifndef DASH_HS_STEER_MAX
#define DASH_HS_STEER_MAX 6     /* steer 绝对上限 (%): V1.116 10->6 随基速同比例 */
#endif
#ifndef DASH_HS_REL_PCT
#define DASH_HS_REL_PCT  50     /* steer 相对基速上限: base*50% (15->7, 72->10) */
#endif
#ifndef DASH_HS_DB_X10
#define DASH_HS_DB_X10   5      /* 航向死区 0.5°, 免抖 */
#endif

/* ---------------- 起步右轮减速偏置（2026-12-17 V1.115） ----------------
 * 起步 dash 段右轮在 dashPwm-steer 的基础上再减 DASH_R_BIAS (%),
 * 用来抵消起步阶段的固定左偏(右轮打滑/阻力大)。0 = 两轮对称。 */
#ifndef DASH_R_BIAS
#define DASH_R_BIAS      0      /* V1.116: 偏置关掉(15:35 用户定 6->0), 先看纯降速 + 航向保持的表现; 缩放公式保留, 改非0即恢复 */
#endif

/* ---------------- API ---------------- */
void     PatternTrigger_Init(void);
void     PatternTrigger_Reset(void);
uint8_t  PatternTrigger_Update(uint8_t mask, int32_t nextTurnX10); /* 返回 TRIG_* */
uint8_t  PatternTrigger_GetType(void);
uint8_t  PatternTrigger_GetHold(void);

/* 起点专用：未开表时由 main 每拍调用。返回 1=本拍接管电机 */
uint8_t  PatternTrigger_StartLineTick(uint8_t mask);

/* 起点撞线预置开关（kz1/kz0） */
void     PatternTrigger_SetArmed(uint8_t en);
uint8_t  PatternTrigger_GetArmed(void);
uint8_t  PatternTrigger_GetDashPhase(void);   /* dz: 0关 1预置 2直行中 3全亮过线中 */

#endif /* __PATTERNTRIGGER_H */
