#include "SprintProfile.h"
#include "LineAlign.h"
#include "RoutePlan.h"

/*
 * 长直加速曲线。SPRINT_EN=0 时 SprintProfile_Core 不参与编译,
 * 两个对外接口直接原样返回 base。
 */

static float    s_gain   = 0.0f;   /* 当前增益 0..1 */
static int32_t  s_lastMm = -1;

static uint8_t  s_active = 0U;     /* 误差门控已通过 */
static uint8_t  s_okF    = 0U;     /* 误差合格连续帧数 */
static uint8_t  s_badF   = 0U;     /* 误差超限连续帧数 */

void SprintProfile_Reset(void)
{
    s_gain   = 0.0f;
    s_lastMm = -1;
    s_active = 0U;
    s_okF    = 0U;
    s_badF   = 0U;
}

#if (SPRINT_EN != 0)

/* 梯形窗口增益: head 后斜坡升到 1, downStart 后斜坡降回 0 */
static float SprintProfile_WindowGain(uint32_t pos, uint32_t head,
                                      uint32_t upEnd, uint32_t downStart,
                                      uint32_t downEnd, uint32_t ramp)
{
    float target = 0.0f;

    if ((pos > head) && (pos < downEnd) && (downStart > upEnd)) {
        if (pos < upEnd) {
            target = (float)(pos - head) / (float)ramp;
        } else if (pos > downStart) {
            target = (float)(downEnd - pos) / (float)ramp;
        } else {
            target = 1.0f;
        }
        if (target < 0.0f) { target = 0.0f; }
        if (target > 1.0f) { target = 1.0f; }
    }
    return target;
}

/* errGate=1: PID 支路, 用误差门控决定是否允许提速; 0: 保持支路 */
static float SprintProfile_Core(int32_t segDoneMm, int32_t segLenMm,
                                int16_t base, uint8_t errGate, float absError,
                                float yawRateAbs)
{
    uint32_t head;
    uint32_t upEnd;
    uint32_t downEnd;
    uint32_t downStart;
    uint32_t pos;
    uint32_t tail;
    uint32_t ramp;
    float    target = 0.0f;
    float    step;
    float    drive;
    int32_t  dsm;
    uint8_t  sprint;

    if ((segLenMm < (int32_t)SP_MIN_LEAD_MM) || (segDoneMm < 0)) {
        SprintProfile_Reset();
        return (float)base;
    }

    /* 冲刺段: 专用头部/斜坡, 无尾部减速 */
    sprint = (RoutePlan_HasAttr(SEG_ATTR_SPRINT) != 0U) ? 1U : 0U;
    if (sprint != 0U) {
        head = (uint32_t)SP_SPRINT_HEAD_MM;
        ramp = (uint32_t)SP_SPRINT_RAMP_MM;
        tail = 0U;
    } else {
        head = (uint32_t)SP_HEAD_MM;
        ramp = (uint32_t)SP_RAMP_MM;

        tail = ((uint32_t)segLenMm * (uint32_t)SP_TAIL_RATIO) / 100U;
        if (tail < (uint32_t)SP_TAIL_MM) {
            tail = (uint32_t)SP_TAIL_MM;
        }
        if (tail > (uint32_t)SP_TAIL_MAX_MM) {
            tail = (uint32_t)SP_TAIL_MAX_MM;
        }
        tail += (uint32_t)SP_TAIL_ADD_MM;
    }
    upEnd = head + ramp;

    /* 段太短放不下"头 + 斜坡 + 尾"就不提速 */
    if ((tail + head + 2U * ramp) >= (uint32_t)segLenMm) {
        SprintProfile_Reset();
        return (float)base;
    }

    if (sprint != 0U) {
        downEnd   = (uint32_t)segLenMm;
        downStart = downEnd;
    } else {
        downEnd   = (uint32_t)segLenMm - tail;
        downStart = downEnd - ramp;
    }
    pos       = (uint32_t)segDoneMm;

    if (errGate != 0U) {
        if (absError <= SP_MAX_ERR) {
            s_badF = 0U;
            if (s_okF < (uint8_t)SP_OK_FRAMES) {
                s_okF++;
            }
            if (s_okF >= (uint8_t)SP_OK_FRAMES) {
                s_active = 1U;
            }
        } else if (absError > SP_EXIT_ERR) {
            s_okF = 0U;
            if (s_badF < (uint8_t)SP_EXIT_FRAMES) {
                s_badF++;
            }
            if (s_badF >= (uint8_t)SP_EXIT_FRAMES) {
                s_active = 0U;
            }
        }
    }

    if ((errGate == 0U) || (s_active != 0U)) {
        target = SprintProfile_WindowGain(pos, head, upEnd, downStart, downEnd, ramp);
    }

    /* 车身还在打转就不提速 */
    if ((SP_YAW_STABLE_DPS > 0.0f) &&
        (yawRateAbs > (float)SP_YAW_STABLE_DPS)) {
        target = 0.0f;
    }

    /* 增益按里程步进逼近目标, 保证变化速率与车速成比例 */
    if ((s_lastMm < 0) || (segDoneMm < s_lastMm)) {
        dsm = 0;
    } else {
        dsm = segDoneMm - s_lastMm;
    }
    s_lastMm = segDoneMm;
    if (dsm > (int32_t)ramp) {
        dsm = (int32_t)ramp;
    }
    step = (float)dsm / (float)ramp;

    if (s_gain < target) {
        s_gain += step;
        if (s_gain > target) { s_gain = target; }
    } else if (s_gain > target) {
        s_gain -= step;
        if (s_gain < target) { s_gain = target; }
    }
    if (s_gain < 0.0f) { s_gain = 0.0f; }
    if (s_gain > 1.0f) { s_gain = 1.0f; }

    drive = (float)base + ((float)SP_TARGET_SPEED - (float)LA_BASE_SPEED) * s_gain;
    if (drive > 100.0f) { drive = 100.0f; }
    if (drive < 0.0f)   { drive = 0.0f; }

    return drive;
}

#endif

int16_t SprintProfile_Base(int32_t segDoneMm, int32_t segLenMm,
                           int16_t base, float absError, float yawRateAbs)
{
#if (SPRINT_EN == 0)
    (void)segDoneMm;
    (void)segLenMm;
    (void)absError;
    (void)yawRateAbs;
    return base;
#else
    float d = SprintProfile_Core(segDoneMm, segLenMm, base, 1U, absError,
                                 yawRateAbs);
    return (int16_t)(d + 0.5f);
#endif
}

float SprintProfile_HoldBase(int32_t segDoneMm, int32_t segLenMm, int16_t base,
                             float yawRateAbs)
{
#if (SPRINT_EN == 0)
    (void)segDoneMm;
    (void)segLenMm;
    (void)yawRateAbs;
    return (float)base;
#else
    return SprintProfile_Core(segDoneMm, segLenMm, base, 0U, 0.0f, yawRateAbs);
#endif
}
