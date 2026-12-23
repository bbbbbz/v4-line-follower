#include "LineAlign.h"
#include "LineSensor.h"
#include "Drive.h"
#include "Imu.h"
#include "RoutePlan.h"
#include "SprintProfile.h"
#include "Tick.h"

/* 8 灯权重: 左负右正, 中心对称 */
static const float s_weight[8] = {
    -LA_W_OUTER, -LA_W_MID, -LA_W_INNER, -LA_W_CENTER,
    +LA_W_CENTER, +LA_W_INNER, +LA_W_MID, +LA_W_OUTER
};

/* ============================== 内部状态 ============================== */
static float    s_lastError    = 0.0f;
static float    s_integral     = 0.0f;
static float    s_prevError    = 0.0f;
static float    s_lastSteer    = 0.0f;
static float    s_lastBase     = (float)LA_BASE_SPEED;
static float    s_appliedSteer = 0.0f;   /* 上一拍实际输出的转向量(斜率限制基准) */
static float    s_yawRateAbs   = 0.0f;

static float    s_slewPerTick  = (float)LA_STEER_SLEW_PER_TICK;
static float    s_slewManual   = 0.0f;   /* 非 0 表示外部手动指定斜率 */
static float    s_steerRatio   = (float)LA_STEER_RATIO;

static uint8_t  s_sensorMask   = 0U;

#if (LA_LOST_HS_EN != 0)
static uint8_t  s_lostHsOn     = 0U;     /* 丢线保持已建立基准航向 */
static int32_t  s_lostYaw0     = 0;
static uint8_t  s_lostHsSeg    = 0xFFU;  /* 换段清空保持状态 */
#endif

static float    s_clipLim      = LA_ERROR_MAX;

#if (LA_WEDGE_EN != 0)
static uint8_t  s_wedgePhase      = (uint8_t)LA_WEDGE_IDLE;
static int8_t   s_wedgeDir        = 0;
static int32_t  s_wedgeBaseYawX10 = 0;
static int32_t  s_wedgeStartMm    = 0;
static uint32_t s_wedgeStartMs    = 0U;
static uint32_t s_wedgeLastTickMs = 0U;
static uint32_t s_wedgePostMs     = 0U;  /* 退出时刻, 非 0 表示处于冷却期 */
static int16_t  s_wedgeOffX10     = 0;
static int16_t  s_wedgeTargetDX10 = 0;
static uint8_t  s_wedgeExitReason = (uint8_t)LA_WX_NONE;
static int32_t  s_wedgeObsBaseYaw = 0;
static int32_t  s_wedgeObsDYaw    = 0;
static int32_t  s_wedgeObsGyro    = 0;
#endif

/* ============================== 误差与速度 ============================== */
/* 加权平均误差: 亮灯权重求平均, 全灭返回 0 */
static float LineAlign_CalcError(uint8_t sensor)
{
    float   sum   = 0.0f;
    uint8_t count = LineSensor_CountActive(sensor);
    uint8_t i;

    if (count == 0U) {
        return 0.0f;
    }
    for (i = 0U; i < 8U; i++) {
        if ((sensor & (uint8_t)(1U << i)) != 0U) {
            sum += s_weight[i];
        }
    }
    return sum / (float)count;
}

/* 巡航基速: 冲刺段在前 LA_SPRINT_STABLE_MM 仍用普通基速 */
static int16_t LineAlign_CruiseBase(void)
{
    if (RoutePlan_HasAttr(SEG_ATTR_SPRINT) == 0U) {
        return (int16_t)LA_BASE_SPEED;
    }

    if (RoutePlan_SegDoneMm() < LA_SPRINT_STABLE_MM) {
        return (int16_t)LA_BASE_SPEED;
    }
    return (int16_t)LA_SPRINT_BASE_SPEED;
}

/* 基速按误差线性减速: base = 巡航基速 - LA_SLOWDOWN * (|e|/LA_ERROR_MAX) */
static float LineAlign_CalcBaseSpeed(float absError)
{
    float t;
    float base;
    float cruise = (float)LineAlign_CruiseBase();

    if (absError > LA_ERROR_MAX) {
        absError = LA_ERROR_MAX;
    }
    t    = absError / LA_ERROR_MAX;
    base = cruise - (float)LA_SLOWDOWN * t;
    return base;
}

/* 进弯限速: 距离触发窗口起点 LA_APPROACH_SLOW_MM 内线性压到 LA_APPROACH_SPEED */
#if (LA_APPROACH_SLOW_EN != 0)
static float LineAlign_ApproachLimit(float v)
{
    int32_t w0;
    int32_t d;
    int32_t dist;
    float   lim;

    if (RoutePlan_PeekTurnX10() == 0) {
        return v;
    }
    w0   = RoutePlan_WindowStartMm();
    d    = RoutePlan_SegDoneMm();
    dist = w0 - d;

    if (dist <= 0) {
        lim = (float)LA_APPROACH_SPEED;
    } else if (dist >= (int32_t)LA_APPROACH_SLOW_MM) {
        return v;
    } else {
        lim = (float)LA_APPROACH_SPEED
            + ((float)LA_BASE_SPEED - (float)LA_APPROACH_SPEED)
              * (float)dist / (float)LA_APPROACH_SLOW_MM;
    }
    if (v > lim) {
        v = lim;
    }
    return v;
}
#else
#define LineAlign_ApproachLimit(v) (v)
#endif

/* 掩码里亮段之间的间隔数: 连续一段返回 0, 分成两段返回 1 */
static uint8_t LineAlign_CountGaps(uint8_t mask)
{
    uint8_t i;
    uint8_t segs = 0U;
    uint8_t prev = 0U;

    for (i = 0U; i < 8U; i++) {
        uint8_t cur = (uint8_t)((mask >> i) & 0x01U);
        if ((cur != 0U) && (prev == 0U)) {
            segs++;
        }
        prev = cur;
    }
    return (uint8_t)((segs == 0U) ? 0U : (segs - 1U));
}

/* ============================== 楔形修正 ============================== */
#if (LA_WEDGE_EN != 0)

/* 退出楔形: 记录原因, 进入冷却期, 清 PID 历史但保留当前输出做衔接 */
static void LineAlign_WedgeExit(uint8_t reason)
{
    s_wedgeExitReason = reason;
    s_wedgePhase = (uint8_t)LA_WEDGE_IDLE;
    s_wedgePostMs = Tick_GetMs();
    if (s_wedgePostMs == 0U) {
        s_wedgePostMs = 1U;  /* 0 保留给"无冷却" */
    }
    s_integral     = 0.0f;
    s_prevError    = 0.0f;
    s_appliedSteer = s_lastSteer;
}

/* 返回 1 表示本拍由楔形接管(已输出 Drive_Arc), 0 表示不启用/已结束 */
static uint8_t LineAlign_WedgeUpdate(uint8_t mask, float error, float absError)
{
    uint8_t  n;
    int32_t  totalMm;
    int32_t  xMm;
    int32_t  targetX10;
    int32_t  dYawX10;
    int16_t  gyroRawX10;
    float    shape;
    float    scale;
    float    off;
    float    steer;
    uint32_t now = Tick_GetMs();

    if (s_wedgePhase == (uint8_t)LA_WEDGE_IDLE) {
        n = LineSensor_CountActive(mask);

        /* 触发条件: 1~2 灯, 误差落在触发带, 陀螺在线, 且不在冷却期 */
        if (((n != 1U) && (n != 2U)) ||
            (absError < (float)LA_WEDGE_ERR_TRIG) ||
            (absError > (float)LA_WEDGE_ERR_MAX) ||
            (Imu_GetStatus() != IMU_STATUS_ONLINE) ||
            ((s_wedgePostMs != 0U) &&
             (Tick_ElapsedMs(s_wedgePostMs) < (uint32_t)LA_WEDGE_POST_MS))) {
            return 0U;
        }
        s_wedgeDir        = (error > 0.0f) ? 1 : -1;
        s_wedgeBaseYawX10 = Imu_GetYawX10();
        s_wedgeStartMm    = RoutePlan_SegDoneMm();
        s_wedgeStartMs    = now;
        s_wedgeLastTickMs = now;
        s_wedgePhase      = (uint8_t)LA_WEDGE_RAMP_IN;

    } else {
        /* 控制中断检测: 两拍间隔过大直接退出 */
        if (Tick_ElapsedMs(s_wedgeLastTickMs) > (uint32_t)LA_WEDGE_CTRL_LOST_MS) {
            LineAlign_WedgeExit((uint8_t)LA_WX_CTRL);
            return 0U;
        }

        if (absError > (float)LA_WEDGE_ERR_MAX) {
            LineAlign_WedgeExit((uint8_t)LA_WX_LAMP);
            return 0U;
        }
        s_wedgeLastTickMs = now;
    }

    n = LineSensor_CountActive(mask);

    /* 灯数异常(0 或 >=3) / 陀螺掉线 / 超时 -> 退出 */
    if ((n == 0U) || (n >= 3U) ||
        (Imu_GetStatus() != IMU_STATUS_ONLINE) ||
        (Tick_ElapsedMs(s_wedgeStartMs) >= (uint32_t)LA_WEDGE_TIMEOUT_MS)) {
        uint8_t why = (uint8_t)LA_WX_LAMP;
        if ((n != 0U) && (n < 3U)) {
            why = (Imu_GetStatus() != IMU_STATUS_ONLINE)
                    ? (uint8_t)LA_WX_IMU : (uint8_t)LA_WX_TIMEOUT;
        }
        LineAlign_WedgeExit(why);
        return 0U;
    }

    /* 车身已摆过中心 -> 退出 */
    if (((s_wedgeDir > 0) && (error <= -1.0f)) ||
        ((s_wedgeDir < 0) && (error >= 1.0f))) {
        LineAlign_WedgeExit((uint8_t)LA_WX_CROSS);
        return 0U;
    }

    /* 按段内里程分三段: 渐入(ramp) -> 保持(cruise) -> 渐出(back) */
    totalMm = (int32_t)LA_WEDGE_RAMP_MM + (int32_t)LA_WEDGE_CRUISE_MM
            + (int32_t)LA_WEDGE_BACK_MM;
    xMm = RoutePlan_SegDoneMm() - s_wedgeStartMm;

    if (xMm < -(int32_t)LA_WEDGE_SEG_BACK_MM) {
        LineAlign_WedgeExit((uint8_t)LA_WX_SEG);
        return 0U;
    }
    if (xMm < 0) { xMm = 0; }
    if (xMm >= totalMm) {
        LineAlign_WedgeExit((uint8_t)LA_WX_DIST);
        return 0U;
    }

    if (xMm < (int32_t)LA_WEDGE_RAMP_MM) {
        shape = (float)xMm / (float)LA_WEDGE_RAMP_MM;
        s_wedgePhase = (uint8_t)LA_WEDGE_RAMP_IN;
    } else if (xMm < (int32_t)LA_WEDGE_RAMP_MM + (int32_t)LA_WEDGE_CRUISE_MM) {
        shape = 1.0f;
        s_wedgePhase = (uint8_t)LA_WEDGE_CRUISE;
    } else {
        int32_t backMm = (int32_t)LA_WEDGE_BACK_MM;
        int32_t remMm  = totalMm - xMm;
        if (backMm <= 0) { backMm = 1; }
        if (remMm > backMm) { remMm = backMm; }
        if (remMm < 0) { remMm = 0; }
        shape = (float)remMm / (float)backMm;
        s_wedgePhase = (uint8_t)LA_WEDGE_BACK;
    }

    /* 目标偏转角 = 最大角 * 形状 * (误差/满量程, 限幅 0..1) */
    scale = absError / (float)LA_WEDGE_ERR_FULL;
    if (scale > 1.0f) { scale = 1.0f; }
    else if (scale < 0.0f) { scale = 0.0f; }
    off = (float)LA_WEDGE_DEG_X10 * shape * scale;

    targetX10 = s_wedgeBaseYawX10 + (int32_t)s_wedgeDir * (int32_t)(off + 0.5f);
    dYawX10   = Imu_GetYawX10() - targetX10;

    gyroRawX10 = Imu_GetGyroZRaw();

    s_wedgeOffX10     = (int16_t)((int32_t)s_wedgeDir * (int32_t)(off + 0.5f));
    s_wedgeTargetDX10 = (int16_t)(targetX10 - s_wedgeBaseYawX10);
    s_wedgeObsBaseYaw = s_wedgeBaseYawX10;
    s_wedgeObsDYaw    = dYawX10;
    s_wedgeObsGyro    = (int32_t)gyroRawX10;

    /* 航向+角速度串级反馈, 输出限幅 LA_WEDGE_STEER_MAX */
    steer = -((float)dYawX10 / 10.0f * (float)LA_WEDGE_HEAD_KP / 100.0f)
            - ((float)gyroRawX10 * (float)LA_WEDGE_RATE_KD / 100.0f);
    if (steer > (float)LA_WEDGE_STEER_MAX) {
        steer = (float)LA_WEDGE_STEER_MAX;
    } else if (steer < -(float)LA_WEDGE_STEER_MAX) {
        steer = -(float)LA_WEDGE_STEER_MAX;
    }

    s_lastSteer    = steer;
    s_appliedSteer = steer;
    s_lastError    = error;
    s_lastBase     = (float)LA_WEDGE_BASE_SPEED;
    Drive_NoteSource(DRV_SRC_PID);
    Drive_Arc((float)LA_WEDGE_BASE_SPEED, steer);
    return 1U;
}
#endif

/* ============================== 生命周期 ============================== */
void LineAlign_Init(void)
{
    LineAlign_Reset();
}

void LineAlign_Reset(void)
{
    s_lastError    = 0.0f;
    s_integral     = 0.0f;
    s_prevError    = 0.0f;
    s_lastSteer    = 0.0f;
    s_lastBase     = (float)LA_BASE_SPEED;
    s_appliedSteer = 0.0f;
    s_yawRateAbs   = 0.0f;
    s_sensorMask   = 0U;
    s_clipLim      = LA_ERROR_MAX;
#if (LA_LOST_HS_EN != 0)
    s_lostHsOn     = 0U;
    s_lostYaw0     = 0;
    s_lostHsSeg    = 0xFFU;
#endif
#if (LA_WEDGE_EN != 0)
    s_wedgePhase      = (uint8_t)LA_WEDGE_IDLE;
    s_wedgeDir        = 0;
    s_wedgeBaseYawX10 = 0;
    s_wedgeStartMm    = 0;
    s_wedgeStartMs    = 0U;
    s_wedgeLastTickMs = 0U;
    s_wedgePostMs     = 0U;
    s_wedgeOffX10     = 0;
    s_wedgeTargetDX10 = 0;
    s_wedgeExitReason = (uint8_t)LA_WX_NONE;
    s_wedgeObsBaseYaw = 0;
    s_wedgeObsDYaw    = 0;
    s_wedgeObsGyro    = 0;
#endif
}

/* ============================== 状态查询 ============================== */
int8_t LineAlign_GetError(void)
{
    float e = s_lastError;
    if (e >= 0.0f) { e += 0.5f; } else { e -= 0.5f; }
    if (e > LA_ERROR_MAX)      { e = LA_ERROR_MAX; }
    else if (e < -LA_ERROR_MAX) { e = -LA_ERROR_MAX; }
    return (int8_t)e;
}

int16_t LineAlign_GetSteerX10(void)
{
    float v = s_lastSteer * 10.0f;
    if (v >= 0.0f) { v += 0.5f; } else { v -= 0.5f; }
    return (int16_t)v;
}

int16_t LineAlign_GetBaseSpeed(void)
{
    float v = s_lastBase;
    if (v >= 0.0f) { v += 0.5f; } else { v -= 0.5f; }
    return (int16_t)v;
}

int16_t LineAlign_GetClipLimitX10(void)
{
    float v = s_clipLim * 10.0f;
    if (v >= 0.0f) { v += 0.5f; } else { v -= 0.5f; }
    return (int16_t)v;
}

int16_t LineAlign_GetWedgePhase(void)
{
#if (LA_WEDGE_EN != 0)
    return (int16_t)s_wedgePhase;
#else
    return 0;
#endif
}
int16_t LineAlign_GetWedgeCruiseMm(void)
{
#if (LA_WEDGE_EN != 0)
    return (int16_t)(int32_t)LA_WEDGE_CRUISE_MM;
#else
    return 0;
#endif
}
int16_t LineAlign_GetWedgeOffX10(void)
{
#if (LA_WEDGE_EN != 0)
    return s_wedgeOffX10;
#else
    return 0;
#endif
}
int16_t LineAlign_GetWedgeTargetDX10(void)
{
#if (LA_WEDGE_EN != 0)
    return s_wedgeTargetDX10;
#else
    return 0;
#endif
}
int16_t LineAlign_GetWedgeExitReason(void)
{
#if (LA_WEDGE_EN != 0)
    return (int16_t)s_wedgeExitReason;
#else
    return 0;
#endif
}
int32_t LineAlign_GetWedgeBaseYawX10(void)
{
#if (LA_WEDGE_EN != 0)
    return s_wedgeObsBaseYaw;
#else
    return 0;
#endif
}
int32_t LineAlign_GetWedgeDYawX10(void)
{
#if (LA_WEDGE_EN != 0)
    return s_wedgeObsDYaw;
#else
    return 0;
#endif
}
int32_t LineAlign_GetWedgeGyroRaw(void)
{
#if (LA_WEDGE_EN != 0)
    return s_wedgeObsGyro;
#else
    return 0;
#endif
}

/* ============================== 主更新 ============================== */
void LineAlign_Update(uint8_t mask)
{
    float   error;
    float   errCtrl;
    float   absError;
    float   derivative;
    float   steer;
    float   base;
    uint8_t n;

    s_sensorMask = mask;
    s_clipLim    = LA_ERROR_MAX;

    n = LineSensor_CountActive(mask);

#if (LA_LOST_HS_EN != 0)
    /* 换段清空丢线保持的基准航向 */
    {
        uint8_t hsSeg = RoutePlan_GetSegIndex();
        if (hsSeg != s_lostHsSeg) {
            s_lostHsSeg = hsSeg;
            s_lostHsOn  = 0U;
        }
    }
#endif

    s_yawRateAbs = 0.0f;
    if (Imu_GetStatus() == IMU_STATUS_ONLINE) {
        s_yawRateAbs = (float)Imu_GetGyroZRaw() / 10.0f;
        if (s_yawRateAbs < 0.0f) { s_yawRateAbs = -s_yawRateAbs; }
    }

    /* ----- 1. 全局灯数门限: 0 灯或多灯不走 PID ----- */
#if (LA_GLOBAL_LAMP_GATE != 0U)
    if ((n == 0U) || (n > (uint8_t)LA_GATE_LAMP_MAX)) {
#if (LA_WEDGE_EN != 0)
        if (s_wedgePhase != (uint8_t)LA_WEDGE_IDLE) {
            LineAlign_WedgeExit((uint8_t)LA_WX_LAMP);
        }
#endif

        {
            float holdBase = SprintProfile_HoldBase(RoutePlan_SegDoneMm(),
                                                    RoutePlan_SegLenMm(),
                                                    LineAlign_CruiseBase(),
                                                    s_yawRateAbs);
            holdBase       = LineAlign_ApproachLimit(holdBase);
            {
                float holdSteer = 0.0f;
#if (LA_LOST_HS_EN != 0)
                /* 仅 0 灯(真丢线)时用陀螺保持出发航向; 多灯直行不加转向 */
                if (n == 0U) {
                    if (Imu_GetStatus() == IMU_STATUS_ONLINE) {
                        if (s_lostHsOn == 0U) {
                            s_lostHsOn = 1U;
                            s_lostYaw0 = Imu_GetYawX10();
                        } else {
                            int32_t yerr = Imu_GetYawX10() - s_lostYaw0;
                            if ((yerr > (int32_t)LA_LOST_HS_DB_X10) ||
                                (yerr < -(int32_t)LA_LOST_HS_DB_X10)) {
                                int32_t s = -(yerr * (int32_t)LA_LOST_HS_KP_X10) / 100;
                                int32_t lim = (int32_t)(holdBase * (float)LA_LOST_HS_REL_PCT / 100.0f);
                                if (lim > (int32_t)LA_LOST_HS_STEER_MAX) {
                                    lim = (int32_t)LA_LOST_HS_STEER_MAX;
                                }
                                if (lim < 1) { lim = 1; }
                                if (s > lim)       { s = lim; }
                                else if (s < -lim) { s = -lim; }
                                holdSteer = (float)s;
                            }
                        }
                    }
                } else {
                    s_lostHsOn = 0U;
                }
#endif
                s_lastSteer    = holdSteer;
                s_appliedSteer = holdSteer;
                s_lastBase     = holdBase;
                Drive_NoteSource(DRV_SRC_LAGATE);
                Drive_Arc(holdBase, holdSteer);
            }
        }
        return;
    }
#endif

    /* 正常灯数: 离开丢线状态 */
#if (LA_LOST_HS_EN != 0)
    s_lostHsOn = 0U;
#endif

    /* ----- 2. 误差与楔形 ----- */
    error = LineAlign_CalcError(mask);
    absError = (error >= 0.0f) ? error : -error;

#if (LA_WEDGE_EN != 0)
    if (LineAlign_WedgeUpdate(mask, error, absError) != 0U) {
        return;
    }
#endif

    /* ----- 3. 控制用误差限幅 ----- */
    errCtrl = error;
#if (LA_TWO_LAMP_ERR_CLIP_EN != 0)
    /* 两灯时把控制误差夹到 LA_TWO_LAMP_ERR_CLIP */
    {
        float lim = (float)LA_TWO_LAMP_ERR_CLIP;
        if ((lim > 0.0f) && ((n == 1U) || (n == 2U))) {
            float aCtrl = (errCtrl >= 0.0f) ? errCtrl : -errCtrl;
            if (aCtrl > lim) {
                errCtrl = (errCtrl >= 0.0f) ? lim : -lim;
            }
            s_clipLim = lim;
        }
    }
#endif

#if (LA_WEDGE_EN != 0)
    /* 楔形刚退出的一小段时间内, 把控制误差夹到 LA_WEDGE_POST_ERR_CLIP */
    if (s_wedgePostMs != 0U) {
        if (Tick_ElapsedMs(s_wedgePostMs) < (uint32_t)LA_WEDGE_POST_MS) {
            float postLim = (float)LA_WEDGE_POST_ERR_CLIP;
            float aCtrl   = (errCtrl >= 0.0f) ? errCtrl : -errCtrl;
            if (aCtrl > postLim) {
                errCtrl = (errCtrl >= 0.0f) ? postLim : -postLim;
            }
            if (s_clipLim > postLim) { s_clipLim = postLim; }
        } else {
            s_wedgePostMs = 0U;
        }
    }
#endif

    /* ----- 4. 基速 ----- */
    base = LineAlign_CalcBaseSpeed(absError);
    s_lastBase = base;

    {
        /* ----- 5. PID ----- */
        float errPid = errCtrl;
#if (LA_PID_ERR_RESTORE_EN != 0)
        /* 反向拉伸: 0~1 映射回 1~2, 保持中心附近斜率 */
        if (errPid > 0.0f) {
            errPid = 2.0f * errPid - 1.0f;
        } else if (errPid < 0.0f) {
            errPid = 2.0f * errPid + 1.0f;
        }
#endif
        /* 积分只在误差较小时累积, 大误差清零防饱和 */
        if ((errPid > -LA_INTEGRAL_GATE) && (errPid < LA_INTEGRAL_GATE)) {
            s_integral += errPid;
            if (s_integral > LA_INTEGRAL_LIMIT) {
                s_integral = LA_INTEGRAL_LIMIT;
            } else if (s_integral < -LA_INTEGRAL_LIMIT) {
                s_integral = -LA_INTEGRAL_LIMIT;
            }
        } else {
            s_integral = 0.0f;
        }

        derivative  = errPid - s_prevError;
        s_prevError = errPid;

        steer = LA_KP  * errPid
              + LA_KNP * errPid * ((errPid >= 0.0f) ? errPid : -errPid)
              + LA_KI  * s_integral
              + LA_KD  * derivative;
    }

    /* ----- 6. 陀螺阻尼 ----- */
    {
        if (Imu_GetStatus() == IMU_STATUS_ONLINE) {
            float dampGain = 1.0f;
#if (LA_TWO_LAMP_DAMP_EN != 0)
            /* 两灯且连续(一个亮段)时按增益放大阻尼 */
            if ((n == 2U) && (LineAlign_CountGaps(mask) == 0U)) {
                dampGain = (float)LA_TWO_LAMP_DAMP_GAIN;
            }
#endif

            /* 误差在回落(误差与微分异号)时加大阻尼 */
            if ((errCtrl * derivative) < 0.0f) {
                dampGain *= (float)LA_RETURN_DAMP_GAIN;
            }
            float yawRateDps = (float)Imu_GetGyroZRaw() / 10.0f;
            float damp = LA_GYRO_DAMP * dampGain * yawRateDps;
            float dampMax = (float)LA_GYRO_DAMP_MAX * dampGain * base / (float)LA_SPEED_REF;
#if (LA_GYRO_DAMP_ERR_SCALE_EN != 0)
            /* 阻尼上限随 |误差| 缩放: 小误差时不许阻尼过大盖过纠偏 */
            {
                float aErr = (error >= 0.0f) ? error : -error;
                float scale = aErr / (float)LA_DAMP_ERR_FULL;
                if (scale > 1.0f) { scale = 1.0f; }
                else if (scale < (float)LA_DAMP_ERR_MIN) { scale = (float)LA_DAMP_ERR_MIN; }
                dampMax *= scale;
            }
#endif
            if (damp > dampMax) { damp = dampMax; }
            else if (damp < -dampMax) { damp = -dampMax; }
            steer -= damp;
        }
    }

    s_lastError = error;

    /* ----- 7. 转向量限幅与斜率限制 ----- */
    {
        float cap = s_steerRatio * base;
        if (cap < (float)LA_STEER_ABS_MIN) {
            cap = (float)LA_STEER_ABS_MIN;
        }
        if (steer > cap)       { steer = cap; }
        else if (steer < -cap) { steer = -cap; }
    }

    {
        if (s_slewManual == 0U) {
            s_slewPerTick = (float)LA_STEER_SLEW_PER_TICK * base / (float)LA_SPEED_REF;
        }
        float maxStep = s_slewPerTick;
        float delta   = steer - s_appliedSteer;

        /* 小误差直接跟, 大误差每拍只允许变化 maxStep */
        if (absError <= (float)LA_SNAP_ERR) {
            s_appliedSteer = steer;
        } else if (delta > maxStep) {
            steer = s_appliedSteer + maxStep;
        } else if (delta < -maxStep) {
            steer = s_appliedSteer - maxStep;
        }

        s_appliedSteer = steer;
    }

    s_lastSteer = steer;

    Drive_NoteSource(DRV_SRC_PID);
    {
        /* 冲刺曲线只改最终输出基速(进弯限速之后再压一次上限) */
        float driveBase = (float)SprintProfile_Base(RoutePlan_SegDoneMm(),
                                                    RoutePlan_SegLenMm(),
                                                    (int16_t)(base + 0.5f),
                                                    absError, s_yawRateAbs);
        driveBase = LineAlign_ApproachLimit(driveBase);
        s_lastBase = driveBase;
        Drive_Arc(driveBase, steer);
    }
}
