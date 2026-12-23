#ifndef __SPRINTPROFILE_H
#define __SPRINTPROFILE_H

#include "stm32f10x.h"

/*
 * =====================================================================
 * SprintProfile —— M6 直线加减速（V2.11 打开）
 * =====================================================================
 * 在路线表保护区间内先加速后减速：
 * 前段从 72 斜坡升到目标速度，中段保持，接近保护段末尾减速回 72，
 * 为进触发窗口和转弯留稳定余量。
 *
 * 数值口径沿用 V8.1 的 LF_BOOST（LineFollower.h:2302~2355）：
 *   目标 95 / HEAD 150 / TAIL 260 / 段长 30% / 上限 900 / 再提前 100 /
 *   斜坡 60 / 段长门槛 500。
 *
 * V2.11 补充（对齐 V8.1 的两个门控）：
 *   GAP-2 误差滞回：只有 |err|<=1.0 连续 5 帧才允许提速，
 *                   |err|>2.5 连续 3 帧立即撤销，中间保持（防抖）。
 *   GAP-1 保向直走：早闸门（0灯/>2灯）帧走 SprintProfile_HoldBase()，
 *                   跳过误差门控，只按里程窗口提/降速，速度连续不抽。
 *
 * 2026-12-11 新增 GAP-3 车头稳定门控：车头角速度超阈值时即使 S4S5 居中
 *   也不给提速增益（s_gain 按里程平滑回落），解决"居中瞬间车头还没与线
 *   平行、一加速就放大纠偏过冲"的问题。
 *
 * 关闭（SPRINT_EN=0）时两个函数都直接返回 base，零行为差异。
 * =====================================================================
 */

#define SPRINT_EN       0       /* 2026-12-17 V1.11: 关闭直道提速层做对比试验 */

#define SP_TARGET_SPEED 110     /* 提速目标占空比 (基准 72; 注意 Core 末尾夹到100, 实际满占空比) */
#define SP_HEAD_MM      150     /* 段首不提速缓冲 */
#define SP_TAIL_MM      260     /* 段尾提前量保底 */
#define SP_TAIL_RATIO   30      /* 段尾动态提前量 = 段长*30% */
#define SP_TAIL_MAX_MM  900     /* 段尾提前量上限 */
#define SP_TAIL_ADD_MM  100     /* 动态值上再统一提前 100mm */
#define SP_RAMP_MM      60      /* 升/降速里程斜坡(通用段) */
#define SP_MIN_LEAD_MM  500     /* 段长小于此值不提速 */

/* ---- 最后冲刺长直专用窗口(仅 SEG_ATTR_SPRINT 段生效, 其余段完全不变) ----
 * 前 SP_SPRINT_HEAD_MM 保持基速不加速; 之后 SP_SPRINT_RAMP_MM 线性提到满速;
 * 到段末不设减速区 —— 满速保持到丢线停车/走满里程。
 * 目标速度仍走 SP_TARGET_SPEED→clamp100, 四个总限幅一个不动。 */
#ifndef SP_SPRINT_HEAD_MM
#define SP_SPRINT_HEAD_MM   200     /* 冲刺段段首不加速距离 */
#endif
#ifndef SP_SPRINT_RAMP_MM
#define SP_SPRINT_RAMP_MM   1000    /* 冲刺段渐加速斜坡(200→1200mm 提到满速) */
#endif

/* ---- GAP-2: 误差滞回门控（数值沿用 V8.1 LF_BOOST_MAX_ERR / EXIT_ERR） ---- */
#define SP_MAX_ERR      1.0f    /* 进入/保持提速的 |err| 上限 */
#define SP_EXIT_ERR     2.5f    /* 撤销提速的 |err| 上限（滞回，防 ±1 抖动横跳） */
#define SP_OK_FRAMES    5       /* 连续居中多少帧才允许提速 (12-11: 3→5, 居中稳一点再加速) */
#define SP_EXIT_FRAMES  3       /* 连续偏出多少帧才撤销提速 */

/* ---- GAP-3: 车头稳定门控（2026-12-11 新增） ----
 * yawRate 绝对值(度/秒)超过此值 → 即使误差居中也不给提速增益,
 * s_gain 按正常里程限速平滑降到 0（不瞬间抽速）。0=关闭本门控。 */
#ifndef SP_YAW_STABLE_DPS
#define SP_YAW_STABLE_DPS   20.0f
#endif

void     SprintProfile_Reset(void);

/*
 * 正常循迹帧（1~2 灯纠偏）：带误差滞回门控。
 * 返回实际交给 Drive_Arc 的基速（已叠加提速增量）。
 */
int16_t  SprintProfile_Base(int32_t segDoneMm, int32_t segLenMm,
                            int16_t base, float absError, float yawRateAbs);

/*
 * 保向直走帧（早闸门 0灯/>2灯）：跳过误差门控，只按里程窗口。
 * 与 SprintProfile_Base 共用同一份 s_gain / s_lastMm，保证
 * "正常循迹 -> 保向 -> 正常循迹"速度连续，不掉回 72。
 */
float    SprintProfile_HoldBase(int32_t segDoneMm, int32_t segLenMm, int16_t base,
                                float yawRateAbs);

#endif /* __SPRINTPROFILE_H */
