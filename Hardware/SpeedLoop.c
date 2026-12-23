#include "SpeedLoop.h"
#include "Motor.h"
#include "Encoder.h"
#include "Serial.h"
#include "TurnCtl.h"

/*
 * 编译期自检: 各上限必须落在 Motor 层允许的范围内,
 * 避免运行时被悄悄砍掉, 表现为"改了参数没反应"。
 */
#if (SL_MAX_PWM > MOTOR_PWM_ABS_MAX)
#error "SL_MAX_PWM 不能大于 MOTOR_PWM_ABS_MAX (会被 Motor 层砍掉)"
#endif
#if (SL_PWM_PERIOD != MOTOR_PWM_RAW_PERIOD)
#error "SL_PWM_PERIOD 必须等于 MOTOR_PWM_RAW_PERIOD, 否则占空比换算会错"
#endif
#if (SL_KICK_PWM_MAX > MOTOR_PWM_ABS_MAX)
#error "SL_KICK_PWM_MAX 不能大于 MOTOR_PWM_ABS_MAX (会被 Motor 层砍掉)"
#endif
#if (SL_KICK_PWM > SL_KICK_PWM_MAX)
#error "SL_KICK_PWM 不能大于 SL_KICK_PWM_MAX (起步就顶格了, 阶梯没有意义)"
#endif

/* 执行流程: 读码盘 CNT 差分 -> 增量式 PI(+前馈) -> Motor_SetPwmRaw()
 * 全程整数运算; Q8 表示放大 256 倍。side: 0=左 1=右。 */

/* ============================== 内部状态 ============================== */
static uint8_t  s_inited    = 0U;
static uint8_t  s_mode      = SL_MODE_OFF;
static uint8_t  s_msDiv     = 0U;     /* 1ms 分频计数 */
static uint8_t  s_stall     = 0U;     /* 堵转标志 */
static uint16_t s_stallCnt  = 0U;     /* 堵转持续拍数 */
static uint8_t  s_suspended = 0U;     /* 转弯期间挂起, 恢复时重装 PID */
static uint8_t  s_outHold   = 0U;     /* 输出保持(只采样不出力) */

static uint16_t s_lastCnt[2] = { 0U, 0U };

static int32_t  s_actualQ8[2] = { 0, 0 };

static int32_t  s_uQ8[2]  = { 0, 0 }; /* 控制输出(Q8) */
static int32_t  s_e1Q8[2] = { 0, 0 }; /* 上拍误差(Q8) */
static int32_t  s_e2Q8[2] = { 0, 0 }; /* 上上拍误差(Q8) */

static int16_t  s_target[2] = { 0, 0 };
static int16_t  s_pwm[2]    = { 0, 0 };
static int16_t  s_err[2]    = { 0, 0 };

static int32_t  s_kp100 = SL_KP_X100;
static int32_t  s_ki100 = SL_KI_X100;
static int32_t  s_kd100 = SL_KD_X100;

static int16_t  s_ffScale = 0;        /* 前馈缩放(%), 0 = 不预装 */

#if (SL_KICK_EN != 0)
static uint8_t  s_kick[2]      = { 0U, 0U };
static uint8_t  s_kickArm[2]   = { 0U, 0U };
static uint8_t  s_kickDir[2]   = { 0U, 0U };
static uint16_t s_kickTicks[2] = { 0U, 0U };
static uint16_t s_kickCount    = 0U;
#endif

/* ============================== 小工具 ============================== */
static int32_t SL_ClampI32(int32_t v, int32_t lo, int32_t hi)
{
    if (v > hi) {
        return hi;
    }
    if (v < lo) {
        return lo;
    }
    return v;
}

static int16_t SL_ClampI16(int32_t v, int32_t lo, int32_t hi)
{
    if (v > hi) {
        return (int16_t)hi;
    }
    if (v < lo) {
        return (int16_t)lo;
    }
    return (int16_t)v;
}

static int32_t SL_AbsI32(int32_t v)
{
    return (v < 0) ? -v : v;
}

/* Q8 -> 整数, 四舍五入(向零方向取整) */
static int16_t SL_Q8ToInt(int32_t q8)
{
    if (q8 >= 0) {
        return (int16_t)((q8 + 128) / 256);
    }
    return (int16_t)((q8 - 128) / 256);
}

/* 前馈: 按目标速度查表式直线给出初始 PWM, 减少闭环起步的积分过程 */
static int32_t SL_FeedForwardQ8(int16_t target)
{
#if (SL_FF_ENABLE != 0)
    int32_t mag;
    int32_t pwm100;

    if (target == 0) {
        return 0;
    }

    mag = (target > 0) ? (int32_t)target : -(int32_t)target;
    pwm100 = (int32_t)SL_FF_BIAS_X100 + ((int32_t)SL_FF_GAIN_X100 * mag);

    pwm100 = (pwm100 * (int32_t)s_ffScale) / 100;

    pwm100 = SL_ClampI32(pwm100, 0, (int32_t)SL_MAX_PWM * 100);

    return (target > 0) ? ((pwm100 * 256) / 100) : -((pwm100 * 256) / 100);
#else
    (void)target;
    return 0;
#endif
}

/* 清空单侧 PID 历史; preload=1 时把输出预装成前馈值 */
static void SL_ResetSidePid(uint8_t side, uint8_t preload)
{
    s_e1Q8[side] = 0;
    s_e2Q8[side] = 0;
    s_err[side]  = 0;

    if (preload != 0U) {
        s_uQ8[side] = SL_ClampI32(SL_FeedForwardQ8(s_target[side]),
                                  -((int32_t)SL_MAX_PWM * 256),
                                  (int32_t)SL_MAX_PWM * 256);
    } else {
        s_uQ8[side] = 0;
    }
}

/* 转弯结束恢复: 预装前馈, 并把首拍误差对齐到当前真实速度 */
static void SL_ResumeSidePid(uint8_t side)
{
    int32_t tgtQ8 = ((int32_t)s_target[side]) << 8;

    SL_ResetSidePid(side, 1U);
    s_e1Q8[side] = tgtQ8 - s_actualQ8[side];
}

static void SL_WriteMotor(void)
{
    Motor_SetPwmRaw(s_pwm[0], s_pwm[1]);
}

/* 读硬件计数并差分出本拍速度; 增量用无符号相减再转有符号, 正确处理 16 位回绕 */
static void SL_SampleEncoders(void)
{
    uint8_t side;

    for (side = 0U; side < 2U; side++) {
        uint16_t now = Encoder_ReadRawCount(side);
        int16_t  d;

        d = (int16_t)(uint16_t)(now - s_lastCnt[side]);
        s_lastCnt[side] = now;

        if ((d > (int16_t)SL_GLITCH_COUNTS) || (d < -(int16_t)SL_GLITCH_COUNTS)) {
            d = 0;
        }

        if (side == 0U) {
#if (ENC_LEFT_INVERT != 0)
            d = (int16_t)(-d);
#endif
        } else {
#if (ENC_RIGHT_INVERT != 0)
            d = (int16_t)(-d);
#endif
        }

        /* 一阶低通: Q8 值按 1/(2^SL_ACT_SHIFT) 逼近新采样 */
        s_actualQ8[side] += ((((int32_t)d) << 8) - s_actualQ8[side])
                            / (1 << SL_ACT_SHIFT);
    }
}

/* ============================== 起步 kick ============================== */
#if (SL_KICK_EN != 0)

/* 返回 1 表示本拍由 kick 接管输出, 调用方跳过 PID */
static uint8_t SL_Kick(uint8_t side, int32_t tgtQ8)
{
    int32_t act   = SL_AbsI32(s_actualQ8[side]);
    uint8_t dir   = (tgtQ8 > 0) ? 1U : 2U;
    int32_t kickPwm;
    int32_t e;

    if (SL_AbsI32(tgtQ8) < ((int32_t)SL_KICK_MIN_TARGET << 8)) {
        return 0U;
    }

    /* 换向或反向目标: 状态归零重来 */
    if (dir != s_kickDir[side]) {
        s_kickDir[side]   = dir;
        s_kick[side]      = 0U;
        s_kickArm[side]   = 0U;
        s_kickTicks[side] = 0U;
    }

    /* 轮子已经转起来: 退出 kick, 把当前 PWM 交给 PID 当起始输出 */
    if (act >= ((int32_t)SL_KICK_RELEASE << 8)) {
        if (s_kick[side] != 0U) {
            s_uQ8[side] = (dir == 1U) ? ((int32_t)SL_KICK_HANDOFF_PWM * 256)
                                      : (-(int32_t)SL_KICK_HANDOFF_PWM * 256);
            s_pwm[side] = (dir == 1U) ? (int16_t)SL_KICK_HANDOFF_PWM
                                      : (int16_t)(-SL_KICK_HANDOFF_PWM);
        }
        s_kick[side]      = 0U;
        s_kickArm[side]   = 0U;
        s_kickTicks[side] = 0U;
        return 0U;
    }

    if (s_kick[side] == 0U) {
        if (s_kickArm[side] < 0xFFU) {
            s_kickArm[side]++;
        }
        if (s_kickArm[side] < (uint8_t)SL_KICK_ARM_TICKS) {
            return 0U;
        }
        s_kick[side]      = 1U;
        s_kickTicks[side] = 0U;
        s_kickCount++;
    }

    /* PWM 阶梯: 每 4 拍加 SL_KICK_STEP, 封顶 SL_KICK_PWM_MAX */
    kickPwm = (int32_t)SL_KICK_PWM
            + ((int32_t)s_kickTicks[side] / 4) * (int32_t)SL_KICK_STEP;
    if (kickPwm > (int32_t)SL_KICK_PWM_MAX) {
        kickPwm = (int32_t)SL_KICK_PWM_MAX;
    }

    s_uQ8[side] = (dir == 1U) ? (kickPwm * 256) : (-kickPwm * 256);
    s_pwm[side] = (int16_t)((dir == 1U) ? kickPwm : -kickPwm);

    e         = tgtQ8 - s_actualQ8[side];
    s_err[side]  = SL_Q8ToInt(e);
    s_e2Q8[side] = s_e1Q8[side];
    s_e1Q8[side] = e;

    s_kickTicks[side]++;
    if (s_kickTicks[side] >= (uint16_t)SL_KICK_MAX_TICKS) {
        s_kick[side]      = 0U;
        s_kickArm[side]   = 0U;
        s_kickTicks[side] = 0U;
    }
    return 1U;
}

static void SL_KickReset(uint8_t side)
{
    s_kick[side]      = 0U;
    s_kickArm[side]   = 0U;
    s_kickDir[side]   = 0U;
    s_kickTicks[side] = 0U;
}
#endif

/* ============================== 速度 PID ============================== */
static void SL_RunSidePid(uint8_t side)
{
    int32_t tgtQ8;
    int32_t e;
    int32_t de;
    int32_t dde;
    int32_t du;
    int32_t u;
    const int32_t uMax = (int32_t)SL_MAX_PWM * 256;

    /* 目标为 0 必须强制输出 0, 否则增量式 PID 会停在上一次输出上 */
    if (s_target[side] == 0) {
        s_uQ8[side]  = 0;
        s_e1Q8[side] = 0;
        s_e2Q8[side] = 0;
        s_err[side]  = 0;
        s_pwm[side]  = 0;
#if (SL_KICK_EN != 0)
        SL_KickReset(side);
#endif
        return;
    }

    tgtQ8 = ((int32_t)s_target[side]) << 8;

#if (SL_KICK_EN != 0)
    if (SL_Kick(side, tgtQ8) != 0U) {
        return;
    }
#endif

    e     = tgtQ8 - s_actualQ8[side];
    de    = e - s_e1Q8[side];
    dde   = e - (2 * s_e1Q8[side]) + s_e2Q8[side];

    s_err[side] = SL_Q8ToInt(e);

    du = ((s_kp100 * de) / 100)
       + ((s_ki100 * e) / 100)
       + ((s_kd100 * dde) / 100);

    s_e2Q8[side] = s_e1Q8[side];
    s_e1Q8[side] = e;

    u = s_uQ8[side];

    /* 已饱和且误差继续推向饱和方向时不再累加(抗积分饱和) */
    if (((u >= uMax) && (du > 0)) || ((u <= -uMax) && (du < 0))) {
        du = 0;
    }

    u += du;

    u = SL_ClampI32(u, -uMax, uMax);

    /* 起转助推: 输出过小且还没到目标速度, 抬到最小可转 PWM */
    if ((s_target[side] > 0) && (u > 0) &&
        (u < ((int32_t)SL_PWM_MIN_RUN * 256)) &&
        (s_actualQ8[side] < tgtQ8)) {
        u = (int32_t)SL_PWM_MIN_RUN * 256;
    } else if ((s_target[side] < 0) && (u < 0) &&
               (u > -((int32_t)SL_PWM_MIN_RUN * 256)) &&
               (s_actualQ8[side] > tgtQ8)) {
        u = -((int32_t)SL_PWM_MIN_RUN * 256);
    }

    s_uQ8[side] = u;
    s_pwm[side] = SL_Q8ToInt(u);
}

/* 堵转检测: 有目标、轮子几乎不动、输出已顶到上限, 持续 SL_STALL_TICKS 拍则置故障 */
static void SL_CheckStall(void)
{
    uint8_t stuck = 0U;
    uint8_t side;

    for (side = 0U; side < 2U; side++) {
        if ((s_target[side] != 0) &&
            (SL_AbsI32(s_actualQ8[side]) <= 256) &&
            (SL_AbsI32(s_uQ8[side]) >= ((int32_t)(SL_MAX_PWM - 2) * 256))) {
            stuck = 1U;
        }
    }

    if (stuck != 0U) {
        if (s_stallCnt < 0xFFFFU) {
            s_stallCnt++;
        }
        if (s_stallCnt >= (uint16_t)SL_STALL_TICKS) {
            s_stall = 1U;
        }
    } else {
        s_stallCnt = 0U;
    }
}

/* ============================== 生命周期 ============================== */
void SpeedLoop_Init(void)
{
    s_lastCnt[0] = Encoder_ReadRawCount(0U);
    s_lastCnt[1] = Encoder_ReadRawCount(1U);

    s_actualQ8[0] = 0;
    s_actualQ8[1] = 0;
    s_pwm[0] = 0;
    s_pwm[1] = 0;
    s_target[0] = 0;
    s_target[1] = 0;
    s_err[0] = 0;
    s_err[1] = 0;

    s_kp100 = SL_KP_X100;
    s_ki100 = SL_KI_X100;
    s_kd100 = SL_KD_X100;

    s_stall = 0U;
    s_stallCnt = 0U;
    s_suspended = 0U;
    s_outHold = 0U;
    s_msDiv = 0U;

    SL_ResetSidePid(0U, 0U);
    SL_ResetSidePid(1U, 0U);

    s_inited = 1U;

    s_mode = (SL_ENABLE_DEFAULT != 0) ? SL_MODE_CLOSED : SL_MODE_OFF;
}

void SpeedLoop_Tick1ms(void)
{
    uint8_t side;

    if (s_inited == 0U) {
        return;
    }

    /* 1ms 分频到 SL_PERIOD_MS */
    s_msDiv++;
    if (s_msDiv < (uint8_t)SL_PERIOD_MS) {
        return;
    }
    s_msDiv = 0U;

    SL_SampleEncoders();

    if (s_mode == SL_MODE_OFF) {
        return;
    }

    if (s_outHold != 0U) {
        return;
    }

    /* 转弯期间让路: 只采样不出力, 恢复后重装 PID */
    if (TurnCtl_IsTurning() != 0U) {
        s_suspended = 1U;

        s_pwm[0] = 0;
        s_pwm[1] = 0;
#if (SL_KICK_EN != 0)
        SL_KickReset(0U);
        SL_KickReset(1U);
#endif
        return;
    }
    if (s_suspended != 0U) {
        s_suspended = 0U;

        SL_ResumeSidePid(0U);
        SL_ResumeSidePid(1U);
    }

    if (s_stall != 0U) {
        s_pwm[0] = 0;
        s_pwm[1] = 0;
        SL_WriteMotor();
        return;
    }

    for (side = 0U; side < 2U; side++) {
        SL_RunSidePid(side);
    }

    SL_WriteMotor();

    SL_CheckStall();
}

void SpeedLoop_SetEnabled(uint8_t en)
{
    if (en == 0U) {
        SpeedLoop_Hold();
        s_mode = SL_MODE_OFF;
        return;
    }

    s_lastCnt[0] = Encoder_ReadRawCount(0U);
    s_lastCnt[1] = Encoder_ReadRawCount(1U);

    s_actualQ8[0] = 0;
    s_actualQ8[1] = 0;
    s_target[0] = 0;
    s_target[1] = 0;
    s_pwm[0] = 0;
    s_pwm[1] = 0;
    s_stall = 0U;
    s_stallCnt = 0U;
    s_suspended = 0U;
    s_outHold = 0U;

    SL_ResetSidePid(0U, 0U);
    SL_ResetSidePid(1U, 0U);

    s_mode = SL_MODE_CLOSED;
}

uint8_t SpeedLoop_IsEnabled(void)
{
    return (s_mode != SL_MODE_OFF) ? 1U : 0U;
}

uint8_t SpeedLoop_GetMode(void)
{
    return s_mode;
}

uint8_t SpeedLoop_OwnsMotor(void)
{
    /* 历史兼容接口: 速度环从不由自己接管电机, 输出始终走 Drive 的百分比通路 */
    return 0U;
}

void SpeedLoop_Reset(void)
{
    s_stall = 0U;
    s_stallCnt = 0U;
    s_suspended = 0U;
    s_outHold = 0U;

    s_target[0] = 0;
    s_target[1] = 0;
    s_pwm[0] = 0;
    s_pwm[1] = 0;

#if (SL_KICK_EN != 0)
    SL_KickReset(0U);
    SL_KickReset(1U);
    s_kickCount = 0U;
#endif

    SL_ResetSidePid(0U, 0U);
    SL_ResetSidePid(1U, 0U);

    if (s_inited != 0U) {
        Motor_SetPwmRaw(0, 0);
    }
}

void SpeedLoop_Hold(void)
{
    s_target[0] = 0;
    s_target[1] = 0;
    s_pwm[0] = 0;
    s_pwm[1] = 0;
    s_stall = 0U;
    s_stallCnt = 0U;
    s_outHold = 0U;

#if (SL_KICK_EN != 0)
    SL_KickReset(0U);
    SL_KickReset(1U);
    s_kickCount = 0U;
#endif

    SL_ResetSidePid(0U, 0U);
    SL_ResetSidePid(1U, 0U);

    if (s_inited != 0U) {
        Motor_SetPwmRaw(0, 0);
    }
}

void SpeedLoop_SuspendOutput(void)
{
    s_target[0] = 0;
    s_target[1] = 0;
    s_pwm[0] = 0;
    s_pwm[1] = 0;
    s_err[0] = 0;
    s_err[1] = 0;
    s_outHold = 1U;

    s_uQ8[0] = 0;
    s_uQ8[1] = 0;
    s_e1Q8[0] = 0;
    s_e1Q8[1] = 0;
    s_e2Q8[0] = 0;
    s_e2Q8[1] = 0;
}

/* 设定目标时的 PID 状态迁移:
 *   新目标为 0           -> 清空
 *   从 0 起步             -> 清空(首拍从 0 开始积分)
 *   正反转直接换向        -> 清空并预装前馈 */
static void SL_ApplyTarget(int16_t left, int16_t right)
{
    int16_t  req[2];
    uint8_t  side;

    s_outHold = 0U;

    req[0] = left;
    req[1] = right;

    for (side = 0U; side < 2U; side++) {
        int16_t oldT = s_target[side];
        int16_t newT = req[side];

        s_target[side] = newT;

        if (newT == 0) {
            SL_ResetSidePid(side, 0U);
        } else if (oldT == 0) {
            SL_ResetSidePid(side, 0U);
        } else if (((oldT > 0) && (newT < 0)) ||
                   ((oldT < 0) && (newT > 0))) {
            SL_ResetSidePid(side, 1U);
        }
    }

    if ((s_target[0] == 0) && (s_target[1] == 0)) {
        s_stall = 0U;
        s_stallCnt = 0U;
    }
}

void SpeedLoop_SetTargetCounts(int16_t left, int16_t right)
{
    SL_ApplyTarget(left, right);
}

/* 百分比(-100..100) 按 SL_COUNTS_AT_100 换算成计数/10ms, 四舍五入 */
void SpeedLoop_SetTargetFromPercent(int16_t left, int16_t right)
{
    int16_t  p[2];
    int16_t  c[2];
    uint8_t  side;

    p[0] = SL_ClampI16(left,  -100, 100);
    p[1] = SL_ClampI16(right, -100, 100);

    for (side = 0U; side < 2U; side++) {
        int32_t mag = (p[side] >= 0) ? (int32_t)p[side] : -(int32_t)p[side];

        int32_t cnt = (mag * (int32_t)SL_COUNTS_AT_100 + 50) / 100;

        c[side] = (int16_t)((p[side] >= 0) ? cnt : -cnt);
    }

    SL_ApplyTarget(c[0], c[1]);
}

void SpeedLoop_SetGainsX100(int32_t kp, int32_t ki, int32_t kd)
{
    s_kp100 = SL_ClampI32(kp, 0, 5000);
    s_ki100 = SL_ClampI32(ki, 0, 2000);
    s_kd100 = SL_ClampI32(kd, 0, 2000);
}

int32_t SpeedLoop_GetKpX100(void)
{
    return s_kp100;
}

int32_t SpeedLoop_GetKiX100(void)
{
    return s_ki100;
}

int32_t SpeedLoop_GetKdX100(void)
{
    return s_kd100;
}

void SpeedLoop_SetFFScale(int16_t scale)
{
    if (scale < 0)   { scale = 0; }
    if (scale > 200) { scale = 200; }
    s_ffScale = scale;
}

int16_t SpeedLoop_GetFFScale(void)
{
    return s_ffScale;
}

int16_t SpeedLoop_GetTarget(uint8_t side)
{
    return (side > 1U) ? 0 : s_target[side];
}

int16_t SpeedLoop_GetActual(uint8_t side)
{
    return (side > 1U) ? 0 : SL_Q8ToInt(s_actualQ8[side]);
}

int16_t SpeedLoop_GetPwm(uint8_t side)
{
    return (side > 1U) ? 0 : s_pwm[side];
}

int16_t SpeedLoop_GetErr(uint8_t side)
{
    return (side > 1U) ? 0 : s_err[side];
}

uint8_t SpeedLoop_GetFault(void)
{
    return s_stall;
}

/* 打印 x100 增益, 例如 235 -> "2.35" */
static void SL_SendGainX100(int32_t x)
{
    int32_t frac;

    if (x < 0) {
        Serial_SendByte('-');
        x = -x;
    }
    Serial_SendInt(x / 100);
    Serial_SendByte('.');
    frac = x % 100;
    if (frac < 10) {
        Serial_SendByte('0');
    }
    Serial_SendInt(frac);
}

void SpeedLoop_ReportLine(void)
{
    Serial_SendString("\r\n[SL] mode=");
    Serial_SendInt((int32_t)s_mode);
    Serial_SendString(" tgt=");
    Serial_SendInt((int32_t)s_target[0]);
    Serial_SendByte(',');
    Serial_SendInt((int32_t)s_target[1]);

    Serial_SendString(" act=");
    Serial_SendInt((int32_t)SL_Q8ToInt(s_actualQ8[0]));
    Serial_SendByte(',');
    Serial_SendInt((int32_t)SL_Q8ToInt(s_actualQ8[1]));

    Serial_SendString(" pwm=");
    Serial_SendInt((int32_t)s_pwm[0]);
    Serial_SendByte(',');
    Serial_SendInt((int32_t)s_pwm[1]);

    Serial_SendString(" err=");
    Serial_SendInt((int32_t)s_err[0]);
    Serial_SendByte(',');
    Serial_SendInt((int32_t)s_err[1]);

    Serial_SendString(" kp=");
    SL_SendGainX100(s_kp100);
    Serial_SendString(" ki=");
    SL_SendGainX100(s_ki100);
    Serial_SendString(" kd=");
    SL_SendGainX100(s_kd100);

    Serial_SendString(" flt=");
    Serial_SendInt((int32_t)s_stall);

#if (SL_KICK_EN != 0)
    Serial_SendString(" kck=");
    Serial_SendInt((int32_t)s_kickCount);
    Serial_SendString(" kk=");
    Serial_SendInt((int32_t)((s_kick[0] != 0U ? 1 : 0) |
                             (s_kick[1] != 0U ? 2 : 0)));
#endif

    Serial_SendString("\r\n");
}

/* 计数/10ms -> mm/s: 每计数 = 141000um / 812 = 173.65um, 10ms 内即 17365um/s */
int32_t SpeedLoop_CountsToMmS(int32_t counts)
{
    return (counts * 17365L) / 1000L;
}

/* 计数/10ms -> 输出轴 rpm x10 (每 10ms 计数 * 6000 / 每圈计数) */
int32_t SpeedLoop_CountsToOutputRpmX10(int32_t counts)
{
    return (counts * 60000L) / (int32_t)ENC_COUNTS_PER_OUTPUT_REV;
}

/* 计数/10ms -> 电机轴 rpm */
int32_t SpeedLoop_CountsToMotorRpm(int32_t counts)
{
    return (counts * 6000L * (int32_t)ENC_GEAR_RATIO) /
           (int32_t)ENC_COUNTS_PER_OUTPUT_REV;
}
