/*
 * =====================================================================
 * LineAlign.c —— M2 直线纠偏（V2 四模块重构）
 * 由 LineFollower.c (V1) 的 PID/阻尼/门控部分平移而来。
 * 职责：只在直线上让车居中。没有转弯、找线、盲走、桥接能力。
 * =====================================================================
 */

#include "LineAlign.h"
#include "LineSensor.h"
#include "Drive.h"
#include "Imu.h"
#include "RoutePlan.h"      /* V2.11: 取本段里程/段长给 SprintProfile */
#include "SprintProfile.h"  /* V2.11: 长直段先加速后减速 */
#include "Tick.h"           /* V2.21: 偏1灯楔形超时 / 余韵计时 */

/*
 * 每路传感器对应的横向权重：左负右正（契约 §4 硬性取值）。
 * 八路分时：-7..+7 对称线性，中间两灯(S4+S5)平均误差为 0。
 */
static const float s_weight[8] = {
    -7.0f, -5.0f, -3.0f, -1.0f, +1.0f, +3.0f, +5.0f, +7.0f
};

static float    s_lastError    = 0.0f;      /* 最近一次的实际误差 */
static float    s_integral     = 0.0f;
static float    s_prevError    = 0.0f;
static float    s_lastSteer    = 0.0f;
static float    s_lastBase     = (float)LA_BASE_SPEED;
static float    s_appliedSteer = 0.0f;      /* 上一拍电机实际看到的 steer */
static float    s_yawRateAbs   = 0.0f;      /* 本拍车头角速度绝对值(度/秒), 供提速门控 */

/* 斜率限幅值（运行时可调） */
static float    s_slewPerTick  = (float)LA_STEER_SLEW_PER_TICK;
static float    s_slewManual   = 0.0f;
static float    s_steerRatio   = (float)LA_STEER_RATIO;

/* 当前传感器掩码（供 GetError 等观测） */
static uint8_t  s_sensorMask   = 0U;

#if (LA_LOST_HS_EN != 0)
static uint8_t  s_lostHsOn     = 0U;    /* 1=正在 0 灯保向且已抓基准航向 */
static int32_t  s_lostYaw0     = 0;     /* 0 灯保向基准航向(0.1°) */
static uint8_t  s_lostHsSeg    = 0xFFU; /* 抓基准时所在段号, 段变则重抓 */
#endif

/* 本帧误差限幅观测值（se= 用）。默认 LA_ERROR_MAX = 未裁剪。 */
static float    s_clipLim      = LA_ERROR_MAX;

#if (LA_WEDGE_EN != 0)
/* V2.21 偏1灯楔形状态（从 V2.2 12:05 能跑版摘出，只保留偏1灯路径）。
 * 段切换走 LineAlign_Reset()，这里必须全部复位。 */
static uint8_t  s_wedgePhase      = (uint8_t)LA_WEDGE_IDLE;
static int8_t   s_wedgeDir        = 0;      /* +1 线在右 / -1 线在左 */
static int32_t  s_wedgeBaseYawX10 = 0;      /* 进入时航向（0.1°） */
static int32_t  s_wedgeStartMm    = 0;      /* 进入时段内里程 */
static uint32_t s_wedgeStartMs    = 0U;
static uint32_t s_wedgeLastTickMs = 0U;     /* 上次被 LineAlign_Update 调用的时刻，判控制权丢失 */
static uint32_t s_wedgePostMs     = 0U;     /* 0 = 无余韵哨兵 */
static int16_t  s_wedgeOffX10     = 0;      /* 观测：本帧目标偏角 */
static int16_t  s_wedgeTargetDX10 = 0;      /* 观测：目标航向-进入航向 */
static uint8_t  s_wedgeExitReason = (uint8_t)LA_WX_NONE;
static int32_t  s_wedgeObsBaseYaw = 0;      /* by= 进入时基准航向 */
static int32_t  s_wedgeObsDYaw    = 0;      /* dy= 本帧 yaw-target */
static int32_t  s_wedgeObsGyro    = 0;      /* gy= 本帧陀螺原始 */
#endif

/* ---------------- 内部工具 ---------------- */

/* 计算加权误差：所有压线通道权重的算术平均，范围 -7.0 ~ +7.0 */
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

/* 计算本轮基础速度（速度自适应） */
static float LineAlign_CalcBaseSpeed(float absError)
{
    float t;
    float base;

    if (absError > LA_ERROR_MAX) {
        absError = LA_ERROR_MAX;
    }
    t    = absError / LA_ERROR_MAX;
    base = (float)LA_BASE_SPEED - (float)LA_SLOWDOWN * t;
    return base;
}

/*
 * 进弯前减速 (2026-12-17 V1.115):
 * 离触发窗口起点还有 LA_APPROACH_SLOW_MM 时开始, 把 driveBase 从
 * LA_BASE_SPEED 线性降到 LA_APPROACH_SPEED; 进窗口后(dist<=0)保持
 * LA_APPROACH_SPEED。末段(转角=0)不减速。只压最终输出, 不影响转向能力。
 */
#if (LA_APPROACH_SLOW_EN != 0)
static float LineAlign_ApproachLimit(float v)
{
    int32_t w0;
    int32_t d;
    int32_t dist;
    float   lim;

    if (RoutePlan_PeekTurnX10() == 0) {
        return v;       /* 末段无转弯: 不减速 */
    }
    w0   = RoutePlan_WindowStartMm();
    d    = RoutePlan_SegDoneMm();
    dist = w0 - d;      /* >0 = 还没到触发窗口 */

    if (dist <= 0) {
        lim = (float)LA_APPROACH_SPEED;    /* 窗口内 / 预进阶段: 恒定低值 */
    } else if (dist >= (int32_t)LA_APPROACH_SLOW_MM) {
        return v;                          /* 离窗口还远: 不动 */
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

/* 压线缺口数（连续段数 - 1），用于判定"连续无缺口" */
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

#if (LA_WEDGE_EN != 0)
/*
 * V2.21 偏1灯楔形：从 V2.2 12:05 能跑版摘出，只保留偏1灯(|err|=2)那一条路径。
 * 去掉了 V2.2 后来为偏多灯加的分级目标角/峰值加码/BACK延后（那些本版本不走）。
 * 偏1灯的公式与逐字行为保持不变：12° 目标角、20+80+30mm 梯形、收角分母 ERR_FULL=2。
 */
static void LineAlign_WedgeExit(uint8_t reason)
{
    s_wedgeExitReason = reason;
    s_wedgePhase = (uint8_t)LA_WEDGE_IDLE;
    s_wedgePostMs = Tick_GetMs();
    if (s_wedgePostMs == 0U) {
        s_wedgePostMs = 1U;   /* 0 是"无余韵"哨兵，不能占 */
    }
    s_integral     = 0.0f;
    s_prevError    = 0.0f;
    s_appliedSteer = s_lastSteer;   /* slew 从最后那个 ≤22 的小舵接上 */
}

/* 返回 1 = 本帧已接管并 Drive_Arc，调用方必须立刻 return；0 = 交回原 PID。 */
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
        /* V2.21 关键：入口下限=偏1灯(2.0)，上限=2.0，|err|>2 的偏多灯一律不接管。
         * IMU 离线无法做航向闭环 -> 降级回 PID；余韵期不重复进楔形。 */
        if (((n != 1U) && (n != 2U)) ||
            (absError < (float)LA_WEDGE_ERR_TRIG) ||
            (absError > (float)LA_WEDGE_ERR_MAX) ||
            (Imu_GetStatus() != IMU_STATUS_ONLINE) ||
            ((s_wedgePostMs != 0U) &&
             (Tick_ElapsedMs(s_wedgePostMs) < (uint32_t)LA_WEDGE_POST_MS))) {
            return 0U;
        }
        s_wedgeDir        = (error > 0.0f) ? 1 : -1;   /* 线偏右 -> 右转 */
        s_wedgeBaseYawX10 = Imu_GetYawX10();
        s_wedgeStartMm    = RoutePlan_SegDoneMm();
        s_wedgeStartMs    = now;
        s_wedgeLastTickMs = now;   /* 建立"连续被调"基准 */
        s_wedgePhase      = (uint8_t)LA_WEDGE_RAMP_IN;
        /* 不 return：本帧立刻开始驱动 */
    } else {
        /* 控制权丢失自检：TurnCtl 转弯期间本函数不被调用，基准航向会过期，
         * 转完第一帧用旧基准会算出满反向舵。间隔 >40ms 即退出重取。 */
        if (Tick_ElapsedMs(s_wedgeLastTickMs) > (uint32_t)LA_WEDGE_CTRL_LOST_MS) {
            LineAlign_WedgeExit((uint8_t)LA_WX_CTRL);
            return 0U;
        }
        /* V2.21: 楔形途中偏差涨过偏1灯范围 -> 交回 PID（偏多灯本版本不纠） */
        if (absError > (float)LA_WEDGE_ERR_MAX) {
            LineAlign_WedgeExit((uint8_t)LA_WX_LAMP);
            return 0U;
        }
        s_wedgeLastTickMs = now;
    }

    n = LineSensor_CountActive(mask);

    /* 形态变坏 / IMU 掉线 / 总超时 => 交回原流程 */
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

    /* 过中线保险：误差符号翻到楔形方向反面 -> 推过头，交回 PID。|err|>=1 避中心抖动。 */
    if (((s_wedgeDir > 0) && (error <= -1.0f)) ||
        ((s_wedgeDir < 0) && (error >= 1.0f))) {
        LineAlign_WedgeExit((uint8_t)LA_WX_CROSS);
        return 0U;
    }

    totalMm = (int32_t)LA_WEDGE_RAMP_MM + (int32_t)LA_WEDGE_CRUISE_MM
            + (int32_t)LA_WEDGE_BACK_MM;   /* 20+80+30 = 130mm */
    xMm = RoutePlan_SegDoneMm() - s_wedgeStartMm;
    /* 段切换自检：里程回退超限即退出，避免带着上段基准跨段纠偏。 */
    if (xMm < -(int32_t)LA_WEDGE_SEG_BACK_MM) {
        LineAlign_WedgeExit((uint8_t)LA_WX_SEG);
        return 0U;
    }
    if (xMm < 0) { xMm = 0; }
    if (xMm >= totalMm) {
        LineAlign_WedgeExit((uint8_t)LA_WX_DIST);
        return 0U;
    }

    /* 里程梯形：目标角由走过的里程决定，off 与 dir 同号且单调收敛。 */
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

    /* 收角：偏1灯收角分母固定 ERR_FULL=2（与 V2.2 偏1灯路径逐字等价）。
     * 车横移 err 变小 -> 系数同比提前收，到中线前把目标角收干净防过冲。 */
    scale = absError / (float)LA_WEDGE_ERR_FULL;
    if (scale > 1.0f) { scale = 1.0f; }
    else if (scale < 0.0f) { scale = 0.0f; }
    off = (float)LA_WEDGE_DEG_X10 * shape * scale;

    targetX10 = s_wedgeBaseYawX10 + (int32_t)s_wedgeDir * (int32_t)(off + 0.5f);
    dYawX10   = Imu_GetYawX10() - targetX10;   /* 0.1° 单位 */
    /* Imu_GetGyroZRaw() 原始值就是 0.1°/s，这里不要再 /10。 */
    gyroRawX10 = Imu_GetGyroZRaw();
    /* 观测字段（不影响控制） */
    s_wedgeOffX10     = (int16_t)((int32_t)s_wedgeDir * (int32_t)(off + 0.5f));
    s_wedgeTargetDX10 = (int16_t)(targetX10 - s_wedgeBaseYawX10);
    s_wedgeObsBaseYaw = s_wedgeBaseYawX10;
    s_wedgeObsDYaw    = dYawX10;
    s_wedgeObsGyro    = (int32_t)gyroRawX10;

    steer = -((float)dYawX10 / 10.0f * (float)LA_WEDGE_HEAD_KP / 100.0f)
            - ((float)gyroRawX10 * (float)LA_WEDGE_RATE_KD / 100.0f);
    if (steer > (float)LA_WEDGE_STEER_MAX) {
        steer = (float)LA_WEDGE_STEER_MAX;
    } else if (steer < -(float)LA_WEDGE_STEER_MAX) {
        steer = -(float)LA_WEDGE_STEER_MAX;
    }

    s_lastSteer    = steer;
    s_appliedSteer = steer;
    s_lastError    = error;        /* 串口 err= 如实反映真实偏差 */
    s_lastBase     = (float)LA_WEDGE_BASE_SPEED;
    Drive_NoteSource(DRV_SRC_PID); /* 沿用 PID 源便于观测 */
    Drive_Arc((float)LA_WEDGE_BASE_SPEED, steer);
    return 1U;
}
#endif  /* LA_WEDGE_EN */

/* ---------------- 公共接口 ---------------- */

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

/* V2.21 偏1灯楔形观测 getter（不影响控制），关闭时返回 0 */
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

/*
 * 每控制拍（5ms）调用一次。mask 由仲裁器传入（本模块不自己读传感器）。
 * 只做"直线居中纠偏"，输出 Drive_Arc。
 */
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
    s_clipLim    = LA_ERROR_MAX;   /* 本帧默认未裁; 命中裁剪再改 */

    /* V3 净身: 本帧灯数只数这一次, 早闸门/裁剪/阻尼三处共用
     * (旧实现在 L439/L467/L613 同一拍数了三遍)。 */
    n = LineSensor_CountActive(mask);

#if (LA_LOST_HS_EN != 0)
    /* 2026-12-17 V1.115: 段切换(转弯后进入新段)时清掉 0 灯保向基准。
     * 转弯期间 LineAlign_Update 不被调用, 旧基准(转前航向)一直留着,
     * 出弯后 0 灯门控那几帧 yerr 直接 40°/几十度 → steer 打满往回掰,
     * 表现为"转完 45° 原地又往左转 35°"(日志 123.5s yaw 90.5→56.3)。 */
    {
        uint8_t hsSeg = RoutePlan_GetSegIndex();
        if (hsSeg != s_lostHsSeg) {
            s_lostHsSeg = hsSeg;
            s_lostHsOn  = 0U;
        }
    }
#endif

    /* GAP-3: 每拍先取一次车头角速度(早闸门帧也要用), IMU 离线时按 0 处理
     * —— 离线不改变原提速行为, 在线才真正挡住"车头没正就加速"。
     * 阻尼块下面自己再读一次 yawRateDps, 两处互不覆盖。 */
    s_yawRateAbs = 0.0f;
    if (Imu_GetStatus() == IMU_STATUS_ONLINE) {
        s_yawRateAbs = (float)Imu_GetGyroZRaw() / 10.0f;
        if (s_yawRateAbs < 0.0f) { s_yawRateAbs = -s_yawRateAbs; }
    }

    /*
     * 早闸门：0 灯或 ≥3 灯 → steer=0 直行，直接 return。
     * 语义：只有 1~2 灯才纠偏；其余形态保持直行（用户总规则）。
     * V3: 能走到本函数后半段的帧, 早闸门必然已放行(1<=n<=2), 所以旧的"末尾门控"
     *     理论上永不成立, 属历史双保险, 已整块删除。
     */
#if (LA_GLOBAL_LAMP_GATE != 0U)
    if ((n == 0U) || (n > (uint8_t)LA_GATE_LAMP_MAX)) {
#if (LA_WEDGE_EN != 0)
        /* 楔形期间形态变坏会先被本早闸门截住，必须在这里正常退出并启动余韵，
         * 否则 s_wedgePhase 残留到下一帧。 */
        if (s_wedgePhase != (uint8_t)LA_WEDGE_IDLE) {
            LineAlign_WedgeExit((uint8_t)LA_WX_LAMP);
        }
#endif
        /*
         * V2.11 GAP-1: 保向直走也沿用提速窗口。
         * 与主 PID 出口共用同一份 s_gain/s_lastMm, 速度跨
         * "正常循迹 -> 保向 -> 正常循迹" 连续, 不会掉回 72 再跳回 95。
         */
        {
            float holdBase = SprintProfile_HoldBase(RoutePlan_SegDoneMm(),
                                                    RoutePlan_SegLenMm(),
                                                    (int16_t)LA_BASE_SPEED,
                                                    s_yawRateAbs);
            holdBase       = LineAlign_ApproachLimit(holdBase);   /* V1.115: 进弯前减速 */
            {
                float holdSteer = 0.0f;
#if (LA_LOST_HS_EN != 0)
                if (n == 0U) {
                    /* 2026-12-17 V1.115: 0 灯保向加航向保持, 锁住刚丢线时的车头方向 */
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

#if (LA_LOST_HS_EN != 0)
    /* 2026-12-17 V1.115: 正常循迹(1~2 灯)期间清掉 0 灯保向基准, 下次丢线重新抓当前航向 */
    s_lostHsOn = 0U;
#endif

    /* 计算加权误差 */
    error = LineAlign_CalcError(mask);
    absError = (error >= 0.0f) ? error : -error;

#if (LA_WEDGE_EN != 0)
    /* V2.21 偏1灯楔形：早闸门之后，1~2 灯且 |err|=2 才接管。
     * 返回 1 = 本帧已 Drive_Arc，不许再让 PID 写第二次。
     * 偏多灯(|err|>2) 在 WedgeUpdate 入口直接返回 0，走下面的原 PID。 */
    if (LineAlign_WedgeUpdate(mask, error, absError) != 0U) {
        return;
    }
#endif

    /* ---- 边缘灯误差裁剪（1 灯或 2 灯帧, 只改送进 PID 的输入） ----
     * 降速/阻尼/串口 err= 仍用原始 error, 这里只算 errCtrl。 */
    errCtrl = error;
#if (LA_TWO_LAMP_ERR_CLIP_EN != 0)
    {
        float lim = (float)LA_TWO_LAMP_ERR_CLIP;
        if ((lim > 0.0f) && ((n == 1U) || (n == 2U))) {
            float aCtrl = (errCtrl >= 0.0f) ? errCtrl : -errCtrl;
            if (aCtrl > lim) {
                errCtrl = (errCtrl >= 0.0f) ? lim : -lim;
            }
            s_clipLim = lim;   /* se=35 = 本帧走了边缘灯收力 */
        }
    }
#endif

#if (LA_WEDGE_EN != 0)
    /* V2.21 余韵：只压送进 PID 的 errCtrl，不改 error/absError
     * —— 降速、串口 err= 仍反映真实偏差。 */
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

    /* ---- 速度自适应（阻尼的 dampMax 依赖 base，必须先算） ---- */
    base = LineAlign_CalcBaseSpeed(absError);
    s_lastBase = base;

    /* ---- PID（用裁剪后的 errCtrl） ---- */
    if ((errCtrl > -LA_INTEGRAL_GATE) && (errCtrl < LA_INTEGRAL_GATE)) {
        s_integral += errCtrl;
        if (s_integral > LA_INTEGRAL_LIMIT) {
            s_integral = LA_INTEGRAL_LIMIT;
        } else if (s_integral < -LA_INTEGRAL_LIMIT) {
            s_integral = -LA_INTEGRAL_LIMIT;
        }
    } else {
        s_integral = 0.0f;
    }

    derivative  = errCtrl - s_prevError;
    s_prevError = errCtrl;

    steer = LA_KP  * errCtrl
          + LA_KNP * errCtrl * ((errCtrl >= 0.0f) ? errCtrl : -errCtrl)
          + LA_KI  * s_integral
          + LA_KD  * derivative;

    /* ---- 陀螺阻尼（必留全套） ----
     * V3 净身: 旧 LA_PLAIN_GYRO_DAMP_EN 开关的两个分支代码逐字相同(恒生效),
     * 开关本身是纯噪音, 已固化删除。 */
    {
        if (Imu_GetStatus() == IMU_STATUS_ONLINE) {
            float dampGain = 1.0f;
#if (LA_TWO_LAMP_DAMP_EN != 0)
            if ((n == 2U) && (LineAlign_CountGaps(mask) == 0U)) {
                dampGain = (float)LA_TWO_LAMP_DAMP_GAIN;
            }
#endif
            /* 误差正在回中(err*derivative<0) → 放大阻尼提前收手, 防冲过中线。
             * 必须放在 #endif 之后用乘法叠加: 放 #if 内会被2灯分支覆盖失效。 */
            if ((errCtrl * derivative) < 0.0f) {
                dampGain *= (float)LA_RETURN_DAMP_GAIN;
            }
            float yawRateDps = (float)Imu_GetGyroZRaw() / 10.0f;
            float damp = LA_GYRO_DAMP * dampGain * yawRateDps;
            float dampMax = (float)LA_GYRO_DAMP_MAX * dampGain * base / (float)LA_SPEED_REF;
#if (LA_GYRO_DAMP_ERR_SCALE_EN != 0)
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

    /* V3 净身: steer 三个阶段各用各的量, s_lastSteer 只在最终输出前赋值一次。
     *   steerRaw = PID + 陀螺阻尼的原始输出
     *   steerCap = 过了转向力道硬上限
     *   steer    = 过了 slew 限斜率, 交给 Drive_Arc 的最终舵量
     * 旧实现对 s_lastSteer 写 4 次, 串口 steer= 显示哪一次全看最后那句, 容易误读。 */
    s_lastError = error;

    /* ---- 转向力道硬上限 ---- */
    {
        float cap = s_steerRatio * base;
        if (cap < (float)LA_STEER_ABS_MIN) {
            cap = (float)LA_STEER_ABS_MIN;
        }
        if (steer > cap)       { steer = cap; }
        else if (steer < -cap) { steer = -cap; }
    }

    /* ---- slew 限斜率 ---- */
    {
        if (s_slewManual == 0U) {
            s_slewPerTick = (float)LA_STEER_SLEW_PER_TICK * base / (float)LA_SPEED_REF;
        }
        float maxStep = s_slewPerTick;
        float delta   = steer - s_appliedSteer;

        if (absError <= (float)LA_SNAP_ERR) {
            s_appliedSteer = steer;
        } else if (delta > maxStep) {
            steer = s_appliedSteer + maxStep;
        } else if (delta < -maxStep) {
            steer = s_appliedSteer - maxStep;
        }

        s_appliedSteer = steer;
    }

    /* 最终舵量: 观测值与电机实际看到的一致 */
    s_lastSteer = steer;

    Drive_NoteSource(DRV_SRC_PID);
    {
        /*
         * V2.11: 只替换"实际交给 Drive_Arc 的基速"。
         * cap/slew/阻尼仍在上面用未提速的 base 算, PID 手感不变。
         * 早闸门(0灯/>2灯)那条 Drive_Arc 不受影响, 仍是 LA_BASE_SPEED。
         */
        float driveBase = (float)SprintProfile_Base(RoutePlan_SegDoneMm(),
                                                    RoutePlan_SegLenMm(),
                                                    (int16_t)(base + 0.5f),
                                                    absError, s_yawRateAbs);
        driveBase = LineAlign_ApproachLimit(driveBase);   /* V1.115: 进弯前减速 */
        s_lastBase = driveBase;      /* 串口 base= 显示实际基速 */
        Drive_Arc(driveBase, steer);
    }
}
