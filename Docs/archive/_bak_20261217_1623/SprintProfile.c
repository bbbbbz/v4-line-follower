/*
 * =====================================================================
 * SprintProfile.c —— M6 直线加减速（V2.11 打开）
 * =====================================================================
 * 口径与 V8.1 的 LF_BOOST 一致：
 *   段首 HEAD 内不提速；HEAD~HEAD+RAMP 线性升到目标；
 *   中段保持；段尾 (downEnd-RAMP, downEnd) 线性降回基准；
 *   downEnd = 段长 - clamp(段长*30%, 260, 900) - 100。
 * 增益按"本帧里程增量"限速逼近，避免单帧从 72 跳到 95。
 * 段长 < 500mm 或窗口被吃光时整段不提速。
 *
 * V2.11 新增两个门控（对齐 V8.1）：
 *   - 误差滞回（GAP-2）：偏线时不提速，回正 3 帧后才提速，
 *     偏出 2.5 以上 3 帧立即撤销；中间区间保持，防 ±1 抖动横跳。
 *   - 保向直走（GAP-1）：早闸门帧走 HoldBase，跳过误差门控，
 *     只按里程窗口，速度跨"正常/保向"连续，不掉回 72。
 * 两者共用同一份 s_gain / s_lastMm。
 * =====================================================================
 */

#include "SprintProfile.h"
#include "LineAlign.h"      /* LA_BASE_SPEED */
#include "RoutePlan.h"      /* RoutePlan_HasAttr / SEG_ATTR_SPRINT */

static float    s_gain   = 0.0f;    /* 平滑增益 [0,1]，Base/HoldBase 共用 */
static int32_t  s_lastMm = -1;      /* 上一帧段内里程 */

/* GAP-2: 误差滞回状态（只在正常循迹帧推进，HoldBase 不碰） */
static uint8_t  s_active = 0U;      /* 1 = 当前允许提速 */
static uint8_t  s_okF    = 0U;      /* 连续居中帧数 */
static uint8_t  s_badF   = 0U;      /* 连续偏出帧数 */

void SprintProfile_Reset(void)
{
    s_gain   = 0.0f;
    s_lastMm = -1;
    s_active = 0U;
    s_okF    = 0U;
    s_badF   = 0U;
}

#if (SPRINT_EN != 0)

/* 按里程窗口算目标增益（三段：斜坡升 / 保持 / 斜坡降）
 * ramp: 升级斜坡长度。冲刺段传 SP_SPRINT_RAMP_MM(=1000), 通用段传 SP_RAMP_MM(=60)。 */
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

/*
 * 核心：窗口 + 误差门控（可选）+ 按里程增量限速。
 *   errGate != 0：正常循迹帧，推进误差滞回；s_active=0 时不提速。
 *   errGate == 0：保向直走帧，跳过误差门控，只按里程窗口；
 *                 不推进也不清除 s_active/s_okF/s_badF（对齐 V8.1）。
 */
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

    /* 段太短 / 里程无效：整段不提速并复位（对齐 V8.1 硬门控） */
    if ((segLenMm < (int32_t)SP_MIN_LEAD_MM) || (segDoneMm < 0)) {
        SprintProfile_Reset();
        return (float)base;
    }

    /* 冲刺段专用窗口: 段首 200mm 不加速, 1000mm 渐加速斜坡, 无尾部减速。
     * 其余段沿用通用 head150/ramp60/tail 曲线, 一个字没改。 */
    sprint = (RoutePlan_HasAttr(SEG_ATTR_SPRINT) != 0U) ? 1U : 0U;
    if (sprint != 0U) {
        head = (uint32_t)SP_SPRINT_HEAD_MM;
        ramp = (uint32_t)SP_SPRINT_RAMP_MM;
        tail = 0U;   /* 不减速: downEnd 顶到段末, downStart==downEnd 使降速分支永不命中 */
    } else {
        head = (uint32_t)SP_HEAD_MM;
        ramp = (uint32_t)SP_RAMP_MM;
        /* 段尾提前量 = clamp(段长*30%, 260, 900) + 100 */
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

    /* 窗口被段首/斜坡吃掉：本段不提速 */
    if ((tail + head + 2U * ramp) >= (uint32_t)segLenMm) {
        SprintProfile_Reset();
        return (float)base;
    }

    if (sprint != 0U) {
        /* 冲刺段不减速: downStart 顶到段末之后, pos 永远追不上, 降速分支不命中 */
        downEnd   = (uint32_t)segLenMm;
        downStart = downEnd;       /* == downEnd: pos<downEnd 时 pos>downStart 恒假 */
    } else {
        downEnd   = (uint32_t)segLenMm - tail;
        downStart = downEnd - ramp;
    }
    pos       = (uint32_t)segDoneMm;

    /* GAP-2: 误差滞回（进入 <=MAX 连续 OK 帧；退出 >EXIT 连续 EXIT 帧） */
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
        /* 中间区间 (MAX_ERR, EXIT_ERR]：保持原状态 */
    }

    if ((errGate == 0U) || (s_active != 0U)) {
        target = SprintProfile_WindowGain(pos, head, upEnd, downStart, downEnd, ramp);
    }

    /* GAP-3 (2026-12-11): 车头还没正(yawRate 超阈值) → 本帧不给提速增益。
     * 不直接清 s_active/s_gain, 让下面的里程限速把 gain 平滑降回 0,
     * 速度连续不抽; 车头稳定后再按窗口重新爬升。 */
    if ((SP_YAW_STABLE_DPS > 0.0f) &&
        (yawRateAbs > (float)SP_YAW_STABLE_DPS)) {
        target = 0.0f;
    }

    /* 按本帧里程增量限速逼近（段切换/倒退时不推进） */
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

    /* 增量叠加在 base 上，保留 LineAlign 原有的误差降速 */
    drive = (float)base + ((float)SP_TARGET_SPEED - (float)LA_BASE_SPEED) * s_gain;
    if (drive > 100.0f) { drive = 100.0f; }
    if (drive < 0.0f)   { drive = 0.0f; }

    return drive;
}

#endif /* SPRINT_EN */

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
