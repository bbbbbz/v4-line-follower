#ifndef __SPRINTPROFILE_H
#define __SPRINTPROFILE_H

/*
 * =====================================================================
 * SprintProfile —— 长直加速曲线(当前关闭: SPRINT_EN = 0)
 * ---------------------------------------------------------------------
 * 所属层次 : 横向控制(辅助)
 * 调用节拍 : 由 LineAlign 每拍调用, 直接返回基速
 * 输入     : 段内里程、段长、当前基速、误差、角速度
 * 输出     : 调整后的基速(百分比)
 * 关键参数 : SPRINT_EN=0 时两个接口原样返回 base
 * 硬件依赖 : 无
 * =====================================================================
 * SPRINT_EN=1 时: 在长直段按窗口增益抬到 SP_TARGET_SPEED, 误差/角速度
 * 超限时退增益; 冲刺段(SEG_ATTR_SPRINT)头部 ramp 更长、无尾部减速。
 * 当前 V4 关闭该功能(仅保留调用壳, 不影响任何控制量)。
 */

#include "stm32f10x.h"

#define SPRINT_EN       0        /* 0 = 关闭, 恒返回输入基速 */

#define SP_TARGET_SPEED 110
#define SP_HEAD_MM      150
#define SP_TAIL_MM      260
#define SP_TAIL_RATIO   30
#define SP_TAIL_MAX_MM  900
#define SP_TAIL_ADD_MM  100
#define SP_RAMP_MM      60
#define SP_MIN_LEAD_MM  500

#ifndef SP_SPRINT_HEAD_MM
#define SP_SPRINT_HEAD_MM   200
#endif
#ifndef SP_SPRINT_RAMP_MM
#define SP_SPRINT_RAMP_MM   1000
#endif

/* 增益门限: 误差小连续确认才抬, 误差大连续确认才退 */
#define SP_MAX_ERR      1.0f
#define SP_EXIT_ERR     2.5f
#define SP_OK_FRAMES    5
#define SP_EXIT_FRAMES  3

/* 车身角速度超过该值直接清增益(dps) */
#ifndef SP_YAW_STABLE_DPS
#define SP_YAW_STABLE_DPS   20.0f
#endif

void     SprintProfile_Reset(void);

/* PID 支路: 带误差门控 */
int16_t  SprintProfile_Base(int32_t segDoneMm, int32_t segLenMm,
                            int16_t base, float absError, float yawRateAbs);

/* 保持支路(灯数门限时): 不带门控 */
float    SprintProfile_HoldBase(int32_t segDoneMm, int32_t segLenMm, int16_t base,
                                float yawRateAbs);

#endif
