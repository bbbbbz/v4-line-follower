/*
 * =====================================================================
 * Odometer.c —— 里程计 (双轮平均 + 单轮兜底)
 * ---------------------------------------------------------------------
 * 所属层次 : 感知
 * 调用节拍 : 5ms (main 控制拍中调用一次)
 * 输入     : Encoder 左右累计计数
 * 输出     : 里程 mm · 标定点以来里程 · 车速 mm/s · 健康/单轮状态
 * 关键参数 : 轮周长 141mm · 812 counts/圈 · 默认标定系数 1000
 * 硬件依赖 : Encoder (TIM3/TIM4)
 * =====================================================================
 */

#include "Odometer.h"
#include "Tick.h"

/* 双轮合计计数到里程的换算分母: 2 轮 × 812 × 1000 (配 um 与 scale) */
#define ODO_DEN_COUNTS      (2L * (int32_t)ENC_COUNTS_PER_OUTPUT_REV)
#define ODO_DEN_COUNTS_MM   (ODO_DEN_COUNTS * 1000L)

#define ODO_SPEED_FILTER_DIV    4

/* 命令在动但连续 40 拍 (200ms) 无计数增量 -> 判堵转 */
#ifndef ODO_STALL_PERIODS
#define ODO_STALL_PERIODS       40
#endif

static int32_t s_sumCounts     = 0;     /* 左右轮增量之和 (未除 2) */

static int32_t s_scale          = ODO_SCALE_DEFAULT;
static int32_t s_markSumCounts = 0;

static int32_t s_consumedLeft  = 0;
static int32_t s_consumedRight = 0;

static int32_t  s_speedMmS  = 0;
static uint32_t s_lastMs    = 0;
static uint8_t  s_hasLastMs = 0;

static uint8_t  s_stallPeriods = 0;
static uint8_t  s_everMoved    = 0;

static uint8_t  s_commandedMoving = 1;
static uint8_t  s_hasCommand      = 0;

/* 对称四舍五入整数除法 (只用 64 位, 避免浮点) */
static int32_t Odo_DivRound(int64_t num, int64_t den)
{
    int64_t d = den;

    if (num >= 0) {
        return (int32_t)((num + d / 2) / d);
    }
    return (int32_t)(-(((-num) + d / 2) / d));
}

static int16_t Odo_ClampToInt16(int32_t v)
{
    if (v > 32767L) {
        return (int16_t)32767;
    }
    if (v < -32768L) {
        return (int16_t)(-32768);
    }
    return (int16_t)v;
}

static uint8_t Odo_IsCommandedMoving(void)
{
    if (s_hasCommand == 0U) {
        return 1U;
    }
    return s_commandedMoving;
}

#if (ODO_SINGLE_WHEEL_FALLBACK != 0)
/* ---------- 单轮兜底状态 ---------- */
static uint32_t s_quietMsLeft  = 0U;    /* 左轮累计静默时间 */
static uint32_t s_quietMsRight = 0U;
static uint8_t  s_singleValid  = 0U;
static uint8_t  s_singleSide   = 0U;
static uint32_t s_quietLastMs  = 0U;
static uint8_t  s_quietHasLast = 0U;

static void Odo_SingleWheelReset(void)
{
    s_quietMsLeft  = 0U;
    s_quietMsRight = 0U;
    s_singleValid  = 0U;
    s_singleSide   = 0U;
    s_quietHasLast = 0U;
}

/*
 * 更新一侧"静默计时": 只要这拍增量达到阈值就清零, 否则累加 dtMs。
 * 返回 1 表示该侧本拍被判定为仍在正常计数。
 */
static uint8_t Odo_SingleUpdateQuiet(int32_t d, uint32_t dtMs, uint32_t *quietMs)
{
    int32_t a = (d < 0) ? -d : d;

    if (a >= (int32_t)ODO_SINGLE_MIN_COUNTS) {
        *quietMs = 0U;
        return 1U;
    }
    if (*quietMs < 0xFFFFFFFFU - dtMs) {
        *quietMs += dtMs;
    }
    return 0U;
}

/*
 * 决定当前是否进入/退出单轮兜底:
 *  侧别判定: 一侧静默 >= 阈值, 另一侧活跃 -> 用活跃侧 ×2;
 *  已兜底时: 原静默侧重新活跃, 或两侧都静默/都活跃 -> 退出兜底。
 */
static void Odo_SingleDecide(uint32_t dtMs)
{
    uint8_t leftAlive  = (s_quietMsLeft  < (uint32_t)ODO_SINGLE_QUIET_MS) ? 1U : 0U;
    uint8_t rightAlive = (s_quietMsRight < (uint32_t)ODO_SINGLE_QUIET_MS) ? 1U : 0U;
    (void)dtMs;

    if (s_singleValid != 0U) {
        if (s_singleSide == (uint8_t)ENC_RIGHT) {
            if ((s_quietMsRight < (uint32_t)ODO_SINGLE_QUIET_MS) || (rightAlive && !leftAlive)) {
                s_singleValid = 0U;
            }
        } else {
            if ((s_quietMsLeft < (uint32_t)ODO_SINGLE_QUIET_MS) || (leftAlive && !rightAlive)) {
                s_singleValid = 0U;
            }
        }
        if (s_singleValid != 0U) {
            return;
        }
    }

    if ((leftAlive != 0U) && (rightAlive == 0U)) {
        s_singleValid = 1U;
        s_singleSide  = (uint8_t)ENC_LEFT;
    } else if ((rightAlive != 0U) && (leftAlive == 0U)) {
        s_singleValid = 1U;
        s_singleSide  = (uint8_t)ENC_RIGHT;
    } else {
        s_singleValid = 0U;
    }
}
#endif

/*
 * 初始化编码器并清空里程状态。
 * 副作用: 调 Encoder_Init(); 以当前编码器累计值作为消费基线。
 */
void Odometer_Init(void)
{
    Encoder_Init();

    s_sumCounts     = 0;
    s_markSumCounts = 0;
    s_speedMmS      = 0;
    s_stallPeriods  = 0;
    s_everMoved     = 0;

    s_commandedMoving = 1U;
    s_hasCommand      = 0U;

    s_consumedLeft  = Encoder_GetTotal(ENC_LEFT);
    s_consumedRight = Encoder_GetTotal(ENC_RIGHT);

#if (ODO_SINGLE_WHEEL_FALLBACK != 0)
    Odo_SingleWheelReset();
#endif

    s_lastMs    = Tick_GetMs();
    s_hasLastMs = 1U;
}

/*
 * 5ms 里程更新: 取左右增量 -> 单轮兜底修正 -> 累计里程 -> 估算车速。
 * 前置: Encoder_Init 已执行; 与 LineSensor/仲裁同拍调用, 顺序不能乱。
 * 副作用: 消耗编码器增量, 更新 s_sumCounts/s_speedMmS/堵转计数。
 */
void Odometer_Update(void)
{
    int32_t  totL;
    int32_t  totR;
    int32_t  dL;
    int32_t  dR;
    int32_t  dSum;
    uint32_t now;
    uint32_t dtMs;

    Encoder_Update();

    totL = Encoder_GetTotal(ENC_LEFT);
    totR = Encoder_GetTotal(ENC_RIGHT);

    dL = totL - s_consumedLeft;
    dR = totR - s_consumedRight;

    now  = Tick_GetMs();
    dtMs = (s_hasLastMs != 0U) ? (uint32_t)(now - s_lastMs) : 0U;

    if ((dL == 0) && (dR == 0) && (dtMs == 0U)) {
        return;
    }

    dSum = dL + dR;

#if (ODO_SINGLE_WHEEL_FALLBACK != 0)
    {
        uint32_t dtQuiet = (s_quietHasLast != 0U) ? (uint32_t)(now - s_quietLastMs) : 0U;

        (void)Odo_SingleUpdateQuiet(dL, dtQuiet, &s_quietMsLeft);
        (void)Odo_SingleUpdateQuiet(dR, dtQuiet, &s_quietMsRight);
        s_quietLastMs  = now;
        s_quietHasLast = 1U;

        Odo_SingleDecide(dtQuiet);

        if (s_singleValid != 0U) {
            dSum = (s_singleSide == (uint8_t)ENC_LEFT) ? (dL * 2) : (dR * 2);
        }
    }
#endif

    if ((dL != 0) || (dR != 0)) {
        s_stallPeriods = 0;
        s_everMoved    = 1U;
    } else if (Odo_IsCommandedMoving() != 0U) {
        if (s_stallPeriods < 0xFFU) {
            s_stallPeriods++;
        }
    } else {
        s_stallPeriods = 0;
    }

    s_sumCounts += dSum;

    if (dtMs > 0U) {
        int32_t rawMmS = Odo_DivRound((int64_t)dSum * (int64_t)ODO_WHEEL_CIRC_UM,
                                      ODO_DEN_COUNTS) / (int32_t)dtMs;
        int32_t step = Odo_DivRound((int64_t)(rawMmS - s_speedMmS),
                                    ODO_SPEED_FILTER_DIV);

        /* 确保即使差值小于 1 也至少走一步, 避免速度永远追不上 */
        if ((step == 0) && (rawMmS != s_speedMmS)) {
            step = (rawMmS > s_speedMmS) ? 1 : -1;
        }
        s_speedMmS += step;
    }

    s_consumedLeft  = totL;
    s_consumedRight = totR;
    s_lastMs        = now;
    s_hasLastMs     = 1U;
}

int32_t Odometer_GetMm(void)
{
    return Odo_DivRound((int64_t)s_sumCounts * (int64_t)ODO_WHEEL_CIRC_UM *
                            (int64_t)s_scale,
                        (int64_t)ODO_DEN_COUNTS_MM * 1000L);
}

int32_t Odometer_GetCounts(void)
{
    return s_sumCounts / 2;
}

void Odometer_Mark(void)
{
    s_markSumCounts = s_sumCounts;
}

int32_t Odometer_SinceMm(void)
{
    return Odo_DivRound((int64_t)(s_sumCounts - s_markSumCounts) *
                            (int64_t)ODO_WHEEL_CIRC_UM * (int64_t)s_scale,
                        (int64_t)ODO_DEN_COUNTS_MM * 1000L);
}

int32_t Odometer_SinceCounts(void)
{
    return (s_sumCounts - s_markSumCounts) / 2;
}

int16_t Odometer_GetSpeedMmS(void)
{
    return Odo_ClampToInt16(s_speedMmS);
}

uint8_t Odometer_IsHealthy(void)
{
    if (Encoder_IsHealthy() == 0U) {
        return 0U;
    }

    /* 从未动过时不判堵转 (上电静止) */
    if ((s_everMoved != 0U) &&
        (Odo_IsCommandedMoving() != 0U) &&
        (s_stallPeriods >= (uint8_t)ODO_STALL_PERIODS)) {
        return 0U;
    }

    return 1U;
}

void Odometer_NotifyCommanded(int16_t leftSpeed, int16_t rightSpeed)
{
    s_hasCommand      = 1U;
    s_commandedMoving = ((leftSpeed != 0) || (rightSpeed != 0)) ? 1U : 0U;

    if (s_commandedMoving == 0U) {
        s_stallPeriods = 0;
    }
}

void Odometer_Reset(void)
{
    s_sumCounts     = 0;
    s_markSumCounts = 0;
    s_speedMmS      = 0;
    s_stallPeriods  = 0;
    s_everMoved     = 0;

    s_consumedLeft  = Encoder_GetTotal(ENC_LEFT);
    s_consumedRight = Encoder_GetTotal(ENC_RIGHT);

#if (ODO_SINGLE_WHEEL_FALLBACK != 0)
    Odo_SingleWheelReset();
#endif

    s_lastMs    = Tick_GetMs();
    s_hasLastMs = 1U;
}

uint8_t Odometer_GetSingleWheelMode(void)
{
#if (ODO_SINGLE_WHEEL_FALLBACK != 0)
    if (s_singleValid == 0U) {
        return 0U;
    }
    return (s_singleSide == (uint8_t)ENC_LEFT) ? 1U : 2U;
#else
    return 0U;
#endif
}

int32_t Odometer_GetScale(void)
{
    return s_scale;
}

void Odometer_SetScale(int32_t scale)
{
    if (scale <= 0L) {
        scale = ODO_SCALE_DEFAULT;
    }
    s_scale = scale;
}

void Odometer_ResetScale(void)
{
    s_scale = ODO_SCALE_DEFAULT;
}
