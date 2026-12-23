#include "TurnCtl.h"
#include "PatternTrigger.h"
#include "Imu.h"
#include "Encoder.h"
#include "Drive.h"
#include "Motor.h"
#include "LineSensor.h"
#include "RoutePlan.h"
#include "LineAlign.h"
#include "Tick.h"
#include "Serial.h"

/*
 * 转弯状态机:
 *   Request -> TC_PREADV(phase 1 按里程预进 / phase 2 等丢线后预进 / phase 3 直接转向)
 *   转向: TC_ACCEL / TC_DECEL / TC_CREEP 按剩余角度切换, 到刹车阈值转 TC_BRAKE
 *   TC_BRAKE -> 停稳后误差小则 TC_DONE(Advance), 误差大且未超精修次数则 TC_CREEP
 *   超时或堵转 -> TC_ABORT
 */

/* ============================== 内部状态 ============================== */
static TC_PID_t   s_pidL, s_pidR;
static int8_t     s_dir        = 1;       /* +1 右转, -1 左转 */
static int32_t    s_targetX10  = 0;       /* 目标角度(绝对值) x10 */
static int32_t    s_yawStart   = 0;       /* 转向起点航向 */
static float      s_omegaPrev  = 0.0f;    /* 角速度斜坡状态(dps) */
static float      s_omegaDes   = 0.0f;    /* 目标角速度(dps) */
static float      s_omegaAct   = 0.0f;    /* 实测角速度(dps) */
static uint32_t   s_startMs    = 0U;      /* 转向开始时刻 */
static uint32_t   s_brakeMs    = 0U;      /* 本次刹车开始时刻 */
static uint32_t   s_stepMs     = 0U;      /* 上次控制计算时刻 */
static uint32_t   s_reportMs   = 0U;
static TC_State_t s_state      = TC_IDLE;
static TC_State_t s_reportedSt = TC_IDLE;
static int32_t    s_peakOver   = 0;       /* 最大过冲 x10 */
static int32_t    s_peakTurn   = 0;       /* 已转过的最大角度 x10(防回弹导致倒退) */
static int16_t    s_pwmL       = 0;
static int16_t    s_pwmR       = 0;
static float      s_brakeThr   = 0.0f;    /* 当前刹车阈值(°) */
static int32_t    s_brkStartTurn = 0;     /* 刹车开始时的角度 */
static float      s_brkW       = 0.0f;    /* 刹车开始时角速度 */
static float      s_aEst       = 0.0f;    /* 减速度估计(°/s^2), 0 = 未学到 */
static uint8_t    s_stillCnt   = 0U;      /* 连续停稳计数 */
static uint8_t    s_finePass   = 0U;      /* 精修次数 */
static int32_t    s_cntLPrev   = 0;
static int32_t    s_cntRPrev   = 0;
static uint8_t    s_active     = 0U;      /* 一次转弯流程进行中 */
static int32_t    s_remainX10  = 0;
static uint32_t   s_stallMs    = 0U;

/* 预进阶段 */
static uint8_t    s_phase      = 0U;
static uint8_t    s_trigType   = 0U;
static int32_t    s_advStartL  = 0;
static int32_t    s_advStartR  = 0;
static uint32_t   s_advStartMs = 0U;
static int32_t    s_lostStartL = 0;       /* 等丢线阶段: 确认丢线时的编码器起点 */
static int32_t    s_lostStartR = 0;
static uint8_t    s_lostSeen   = 0U;

/* ============================== 小工具 ============================== */
static float TC_Abs(float x) { return (x >= 0.0f) ? x : -x; }

static float TC_Clamp(float x, float lo, float hi)
{
    if (x < lo) { return lo; }
    if (x > hi) { return hi; }
    return x;
}

/* 浮点 PWM 限幅到 Motor 允许的百分比范围并取整 */
static int16_t TC_FloatToPwm(float x)
{
    if (x > (float)MOTOR_SPEED_MAX) { return MOTOR_SPEED_MAX; }
    if (x < (float)MOTOR_SPEED_MIN) { return MOTOR_SPEED_MIN; }
    return (int16_t)x;
}

static void TC_PidInit(TC_PID_t *p, float kp, float ki, float kd,
                       float lo, float hi)
{
    p->kp = kp; p->ki = ki; p->kd = kd;
    p->outMin = lo; p->outMax = hi;
    p->integral = 0.0f;
    p->prevErr = 0.0f;
}

/* 位置式 PI(D): 输出试算饱和时本拍不积分(抗饱和), 积分另有限幅 */
static float TC_PidCalc(TC_PID_t *p, float err)
{
    float integ = p->integral + err * PT_DT_S;
    float out;
    float trial = p->kp * err + p->ki * integ;
    if (trial > p->outMax || trial < p->outMin) {
        integ = p->integral;
    }
    p->integral = TC_Clamp(integ, -PT_VEL_I_LIMIT, PT_VEL_I_LIMIT);
    out = p->kp * err + p->ki * p->integral
        + p->kd * (err - p->prevErr) / PT_DT_S;
    p->prevErr = err;
    return TC_Clamp(out, p->outMin, p->outMax);
}

/* 轮速前馈: 死区 + 线性的 PWM 初值, 与 PI 叠加 */
static float TC_VelFeedforward(float cpsTarget)
{
    float mag, ff;
    if (cpsTarget > -1.0f && cpsTarget < 1.0f) {
        return 0.0f;
    }
    mag = TC_Abs(cpsTarget);
    ff  = PT_PWM_DEADBAND + mag * PT_VEL_FF_GAIN;
    if (ff > PT_PWM_MAX) {
        ff = PT_PWM_MAX;
    }
    return (cpsTarget > 0.0f) ? ff : -ff;
}

/* 预进直行: 一般用进弯限速, 末段按 TAPER 再降一档 */
static void TC_PreAdvanceDrive(float remainMm)
{
    int16_t spd = (int16_t)LA_APPROACH_SPEED;
#if (TURN_PREADV_TAPER_EN != 0)
    if (remainMm <= (float)TURN_PREADV_TAPER_MM) {
        spd = (int16_t)TURN_PREADV_TAPER_SPEED;
    }
#else
    (void)remainMm;
#endif
    Drive_NoteSource(DRV_SRC_TCPREADV);
    Drive_SetWheel(spd, spd);
}

/* 转向输出: 非零 PWM 不得小于死区(否则电机不转), 再用百分比通路发给 Motor */
static void TC_DriveMotors(int16_t pwmL, int16_t pwmR)
{
    Drive_NoteSource(DRV_SRC_TCTURN);
    if (pwmL > 0 && pwmL < PT_PWM_DEADBAND) { pwmL = PT_PWM_DEADBAND; }
    if (pwmL < 0 && pwmL > -PT_PWM_DEADBAND) { pwmL = -PT_PWM_DEADBAND; }
    if (pwmR > 0 && pwmR < PT_PWM_DEADBAND) { pwmR = PT_PWM_DEADBAND; }
    if (pwmR < 0 && pwmR > -PT_PWM_DEADBAND) { pwmR = -PT_PWM_DEADBAND; }
    Motor_Set(DRV_CH_LEFT,  pwmL);
    Motor_Set(DRV_CH_RIGHT, pwmR);
}

/* ============================== 状态切换 ============================== */
static void TC_EnterTurn(int32_t yawX10, uint32_t now)
{
    s_yawStart = yawX10;
    s_startMs  = now;
    s_stepMs   = 0U;
    s_cntLPrev = Encoder_GetTotal(ENC_LEFT);
    s_cntRPrev = Encoder_GetTotal(ENC_RIGHT);
    s_phase    = 3U;
    s_state    = TC_ACCEL;
}

static void TC_BrakeMotors(void)
{
    Drive_NoteSource(DRV_SRC_TCBRAKE);
    Motor_BrakeAll();
}

/* ============================== 日志 ============================== */
static void TC_ReportLine(TC_State_t st, int32_t errX10, int32_t turnedX10)
{
    Serial_SendString("\r\n[TC] st=");
    Serial_SendInt((int32_t)st);
    Serial_SendString(" t=");
    Serial_SendInt((int32_t)(Tick_GetMs() - s_startMs));
    Serial_SendString(" err=");
    Serial_SendInt(errX10);
    Serial_SendString(" turn=");
    Serial_SendInt(turnedX10);
    Serial_SendString(" wd=");
    Serial_SendInt((int32_t)(s_omegaDes * 10.0f));
    Serial_SendString(" wa=");
    Serial_SendInt((int32_t)(s_omegaAct * 10.0f));
    Serial_SendString(" pwm=");
    Serial_SendInt((int32_t)s_pwmL);
    Serial_SendByte(',');
    Serial_SendInt((int32_t)s_pwmR);
}

static void TC_ReportFinal(TC_State_t st, int32_t errX10, int32_t turnedX10)
{
    Serial_SendString("\r\n[TC] FINISH st=");
    Serial_SendInt((int32_t)st);
    Serial_SendString(" tgt=");
    Serial_SendInt(s_targetX10);
    Serial_SendString(" turn=");
    Serial_SendInt(turnedX10);
    Serial_SendString(" err=");
    Serial_SendInt(errX10);
    Serial_SendString(" peakOver=");
    Serial_SendInt(s_peakOver);
    Serial_SendString(" t=");
    Serial_SendInt((int32_t)(Tick_GetMs() - s_startMs));
    Serial_SendString("\r\n");
}

/* ============================== 测量 ============================== */
/* 由左右编码器增量算车身角速度(dps), 右转为正 */
static float TC_MeasureOmega(void)
{
    int32_t cntL = Encoder_GetTotal(ENC_LEFT);
    int32_t cntR = Encoder_GetTotal(ENC_RIGHT);
    int16_t dL = (int16_t)(cntL - s_cntLPrev);
    int16_t dR = (int16_t)(cntR - s_cntRPrev);
    float vL, vR;
    s_cntLPrev = cntL;
    s_cntRPrev = cntR;
    vL = (float)dL * PT_MM_PER_COUNT / PT_DT_S;
    vR = (float)dR * PT_MM_PER_COUNT / PT_DT_S;
    return (vL - vR) / PT_TRACK_WIDTH_MM * (180.0f / 3.14159265f);
}

/* 从起点起左右轮平均前进距离(mm) */
static float TC_AdvMm(int32_t startL, int32_t startR)
{
    int32_t dL = (int32_t)(Encoder_GetTotal(ENC_LEFT)  - startL);
    int32_t dR = (int32_t)(Encoder_GetTotal(ENC_RIGHT) - startR);
    if (dL < 0) { dL = -dL; }
    if (dR < 0) { dR = -dR; }
    return (float)(dL + dR) * 0.5f * PT_MM_PER_COUNT;
}

/* ============================== 对外接口 ============================== */
void TurnCtl_Init(void)
{
    TC_PidInit(&s_pidL, PT_VEL_KP, PT_VEL_KI, 0.0f, PT_PI_LIMIT_NEG, PT_PI_LIMIT);
    TC_PidInit(&s_pidR, PT_VEL_KP, PT_VEL_KI, 0.0f, PT_PI_LIMIT_NEG, PT_PI_LIMIT);
    s_state      = TC_IDLE;
    s_active     = 0U;
    s_phase      = 0U;
    s_trigType   = 0U;
    s_cntLPrev = Encoder_GetTotal(ENC_LEFT);
    s_cntRPrev = Encoder_GetTotal(ENC_RIGHT);
}

uint8_t TurnCtl_Request(int32_t angleX10, uint8_t trigType)
{
    int8_t dir;
    int32_t tgt;

    if (angleX10 == 0) {
        return 0U;
    }
    if (s_active != 0U) {
        return 0U;
    }
    if (Imu_GetStatus() == IMU_STATUS_OFFLINE) {
        return 0U;
    }

    dir = (angleX10 >= 0) ? 1 : -1;
    tgt = (angleX10 >= 0) ? angleX10 : -angleX10;

    s_dir       = dir;
    s_targetX10 = tgt;
    s_trigType  = trigType;
    s_yawStart  = Imu_GetYawX10();
    s_omegaPrev = (float)dir * PT_ACCEL_KICK_DPS;
    s_omegaDes  = 0.0f;
    s_omegaAct  = 0.0f;
    s_startMs   = Tick_GetMs();
    s_brakeMs   = 0U;
    s_stepMs    = 0U;
    s_reportMs  = Tick_GetMs();
    s_state     = TC_PREADV;
    s_reportedSt = TC_IDLE;
    s_peakOver  = 0;
    s_peakTurn  = 0;
    s_pwmL = 0; s_pwmR = 0;
    s_stallMs   = 0U;
    s_brakeThr  = PT_BRAKE_BASE_DEG;
    s_finePass  = 0U;
    s_cntLPrev = Encoder_GetTotal(ENC_LEFT);
    s_cntRPrev = Encoder_GetTotal(ENC_RIGHT);
    s_active    = 1U;
    s_remainX10 = tgt;

    s_advStartL  = Encoder_GetTotal(ENC_LEFT);
    s_advStartR  = Encoder_GetTotal(ENC_RIGHT);
    s_advStartMs = Tick_GetMs();
    s_lostStartL = 0;
    s_lostStartR = 0;
    s_lostSeen   = 0U;

    /* 按触发类型选择预处理方式 */
    if (trigType == TRIG_POINT) {
        /* 点触发: 不预进直接转 */
        s_phase    = 3U;
        s_yawStart = Imu_GetYawX10();
        s_startMs  = Tick_GetMs();
        s_state    = TC_ACCEL;
    } else if ((trigType == TRIG_RIGHT90) || (trigType == TRIG_DIAG45) ||
               (trigType == TRIG_TRAPEZOID)) {
        /* 已见灯型: 先按里程预进 */
        s_phase = 1U;
    } else {
        /* 丢线类: 先直行等全灭, 再按里程预进 */
        s_phase = 2U;
    }

    Serial_SendString("\r\n[TC] BEGIN tgt=");
    Serial_SendInt(angleX10);
    Serial_SendString(" dir=");
    Serial_SendInt((int32_t)dir);
    Serial_SendString(" type=");
    Serial_SendInt((int32_t)trigType);
    Serial_SendString(" yaw0=");
    Serial_SendInt(s_yawStart);
    Serial_SendString("\r\n");
    return 1U;
}

void TurnCtl_Abort(void)
{
    s_active = 0U;
    s_state  = TC_ABORT;
    s_phase  = 0U;
    Motor_StopAll();
}

uint8_t TurnCtl_OwnsMotor(void) { return s_active; }
uint8_t TurnCtl_IsTurning(void)
{
    return (uint8_t)(((s_active != 0U) && (s_phase == 3U)) ? 1U : 0U);
}
uint8_t TurnCtl_IsDone(void)
{
    return (uint8_t)((s_state == TC_DONE) ? 1U : 0U);
}
int32_t TurnCtl_GetRemainX10(void) { return s_remainX10; }
uint8_t TurnCtl_GetPhase(void)     { return s_phase; }

/* ============================== 主任务(每拍调用) ============================== */
void TurnCtl_Task(void)
{
    uint32_t now;
    int32_t  yawX10;
    int32_t  turnedX10, errX10, over;
    float    errAbsDeg;
    uint8_t  stateChanged, timeToReport;
    int16_t  pwmL, pwmR;

    if (s_active == 0U) {
        return;
    }

    now   = Tick_GetMs();
    yawX10 = Imu_GetYawX10();

    /* ----- 阶段 1: 按里程预进 ----- */
    if (s_phase == 1U) {
        float mm = TC_AdvMm(s_advStartL, s_advStartR);
        float advTarget = (s_trigType == TRIG_DIAG45)
                          ? (float)TURN_DIAG45_ADV_MM : (float)TURN_PRE_ADV_MM;

        advTarget += (float)RoutePlan_CurAdvAddMm();
        if ((mm >= advTarget) ||
            (Tick_ElapsedMs(s_advStartMs) >= (uint32_t)TURN_PRE_ADV_TIMEOUT_MS)) {
            TC_EnterTurn(yawX10, now);
            Serial_SendString("\r\n[TC] PREADV done mm=");
            Serial_SendInt((int32_t)mm);
            Serial_SendString("\r\n");
        } else {
            TC_PreAdvanceDrive(advTarget - mm);
            return;
        }
    } else if (s_phase == 2U) {
        /* ----- 阶段 2: 先直行等丢线(或等满距离/超时), 再按里程预进 ----- */
        uint8_t mask = LineSensor_ReadAll();
        if (s_lostSeen == 0U) {
            if (mask == 0U) {
                /* 看到真丢线: 记下此刻位置作为预进起点 */
                s_lostSeen   = 1U;
                s_lostStartL = Encoder_GetTotal(ENC_LEFT);
                s_lostStartR = Encoder_GetTotal(ENC_RIGHT);
                s_advStartMs = now;
            } else if ((Tick_ElapsedMs(s_advStartMs) >= (uint32_t)TURN_PRE_ADV_TIMEOUT_MS) ||
                       (TC_AdvMm(s_advStartL, s_advStartR) >= (float)TURN_PRE_ADV_MAX_MM)) {
                /* 一直没丢线, 超时或走满上限: 也按当前位置起算 */
                s_lostSeen   = 1U;
                s_lostStartL = Encoder_GetTotal(ENC_LEFT);
                s_lostStartR = Encoder_GetTotal(ENC_RIGHT);
                s_advStartMs = now;
            } else {
                TC_PreAdvanceDrive(9999.0f);
                return;
            }
        }

        {
            float mm = TC_AdvMm(s_lostStartL, s_lostStartR);
            float advTarget = (float)TURN_LOST_ADV_MM + (float)RoutePlan_CurAdvAddMm();
            if ((mm >= advTarget) ||
                (Tick_ElapsedMs(s_advStartMs) >= (uint32_t)TURN_PRE_ADV_TIMEOUT_MS)) {
                TC_EnterTurn(yawX10, now);
                Serial_SendString("\r\n[TC] PREADV(lost) done mm=");
                Serial_SendInt((int32_t)mm);
                Serial_SendString("\r\n");
            } else {
                TC_PreAdvanceDrive(advTarget - mm);
                return;
            }
        }
    }

    /* ----- 阶段 3: 转向角度计算 ----- */
    turnedX10 = (int32_t)s_dir * (yawX10 - s_yawStart);
    if (turnedX10 < 0) { turnedX10 = 0; }
    /* 取历史最大转角: 车身回弹时不让"已转角度"倒退 */
    if (turnedX10 > s_peakTurn) {
        s_peakTurn = turnedX10;
    } else {
        turnedX10 = s_peakTurn;
    }
    errX10 = s_targetX10 - turnedX10;
    if (errX10 < 0) { errX10 = 0; }
    s_remainX10 = errX10;

    errAbsDeg = (float)errX10 / 10.0f;

    over = turnedX10 - s_targetX10;
    if (over > s_peakOver) { s_peakOver = over; }

    /* 转向总超时 */
    if (Tick_ElapsedMs(s_startMs) > PT_ROUTE_TIMEOUT_MS) {
        TC_ReportFinal(TC_ABORT, errX10, turnedX10);
        s_active = 0U;
        s_phase  = 0U;
        s_state  = TC_ABORT;
        Motor_StopAll();
        return;
    }

    /* 动态刹车阈值: 基础阈值 + 按当前角速度预测的滑行角 */
    {
        float w = TC_Abs(s_omegaAct);
        float coastDeg;
        if (s_aEst < 1.0f) { s_aEst = PT_BRAKE_DECEL_DPS2; }
        coastDeg = (w * w) / (2.0f * s_aEst * PT_BRAKE_PRED_A_FACTOR);
        if (coastDeg > PT_BRAKE_COAST_MAX_DEG) { coastDeg = PT_BRAKE_COAST_MAX_DEG; }
        s_brakeThr = PT_BRAKE_BASE_DEG + coastDeg;
    }

    /* ----- 进入/保持刹车阶段 ----- */
    if ((errAbsDeg <= s_brakeThr) || (turnedX10 >= s_targetX10)) {
        s_state     = TC_BRAKE;
        s_omegaPrev = 0.0f;
        s_omegaDes  = 0.0f;
        s_pwmL = 0; s_pwmR = 0;
        TC_BrakeMotors();

        if (s_brakeMs == 0U) {
            s_brakeMs      = now;
            s_brkStartTurn = turnedX10;
            s_brkW         = TC_Abs(s_omegaAct);
            s_stillCnt     = 0U;
        }

        if ((s_stepMs == 0U) || (Tick_ElapsedMs(s_stepMs) >= PT_PERIOD_MS)) {
            s_omegaAct = TC_MeasureOmega();
            s_stepMs = now;
        }

        /* 停稳判定: 陀螺在线时用角速度, 否则用轮速 */
        {
            uint8_t imuOk = (Imu_GetStatus() == IMU_STATUS_ONLINE) ? 1U : 0U;
            int32_t gRaw  = (int32_t)Imu_GetGyroZRaw();
            uint8_t still;
            if (gRaw < 0) { gRaw = -gRaw; }
            if (imuOk != 0U) {
                still = (gRaw <= (int32_t)PT_BRAKE_STOP_GYRO_LSB) ? 1U : 0U;
            } else {
                still = (TC_Abs(s_omegaAct) <= PT_BRAKE_STOP_DPS) ? 1U : 0U;
            }
            if (still != 0U) {
                if (s_stillCnt < 255U) { s_stillCnt++; }
            } else {
                s_stillCnt = 0U;
            }
        }

        if ((s_stillCnt >= PT_BRAKE_STILL_CONFIRM) ||
            (Tick_ElapsedMs(s_brakeMs) >= PT_BRAKE_MAX_MS)) {
            turnedX10 = (int32_t)s_dir * (yawX10 - s_yawStart);
            errX10    = s_targetX10 - turnedX10;

            /* 还差得多且没到最长刹车时间: 继续等车滑完 */
            {
                int32_t absE = (errX10 < 0) ? -errX10 : errX10;
                if ((absE > (int32_t)(PT_FINE_TRIM_MAX_DEG * 10.0f)) &&
                    (Tick_ElapsedMs(s_brakeMs) < PT_BRAKE_MAX_MS)) {
                    s_stillCnt = 0U;
                    return;
                }
            }

#if (PT_BRAKE_A_LEARN_EN != 0)
            /* 用本次刹车实际滑行角反推减速度, EMA 更新 s_aEst */
            {
                int32_t coastX10 = turnedX10 - s_brkStartTurn;
                if ((s_brkW > 100.0f) && (coastX10 > 20)) {
                    float aMeas = (s_brkW * s_brkW) /
                                  (2.0f * ((float)coastX10 / 10.0f));
                    if (aMeas < PT_BRAKE_A_MIN) { aMeas = PT_BRAKE_A_MIN; }
                    if (aMeas > PT_BRAKE_A_MAX) { aMeas = PT_BRAKE_A_MAX; }
                    if (s_aEst < 1.0f) { s_aEst = aMeas; }
                    s_aEst += PT_BRAKE_A_EMA * (aMeas - s_aEst);
                }
            }
#endif

            /* 误差超过精修门限且次数未用尽: 低速补转 */
            if ((errX10 > (int32_t)(PT_FINE_TRIM_DEG * 10.0f)) &&
                (s_finePass < 2U)) {
                s_yawStart  = yawX10;
                s_targetX10 = errX10;
                s_peakTurn  = 0;
                s_omegaPrev = 0.0f;
                s_omegaDes  = 0.0f;
                s_omegaAct  = 0.0f;
                s_brakeMs   = 0U;
                s_stepMs    = 0U;
                s_finePass++;
                s_state     = TC_CREEP;
                TC_PidInit(&s_pidL, PT_VEL_KP, PT_VEL_KI, 0.0f, PT_PI_LIMIT_NEG, PT_PI_LIMIT);
                TC_PidInit(&s_pidR, PT_VEL_KP, PT_VEL_KI, 0.0f, PT_PI_LIMIT_NEG, PT_PI_LIMIT);
                TC_ReportLine(s_state, errX10, turnedX10);
                s_reportedSt = s_state;
                return;
            }

            /* 完成 */
            TC_ReportFinal(TC_DONE, errX10, turnedX10);
            s_active = 0U;
            s_state  = TC_DONE;
            s_phase  = 0U;
            Motor_StopAll();

            RoutePlan_Advance();
            return;
        }
        if (s_state != s_reportedSt) {
            TC_ReportLine(s_state, errX10, turnedX10);
            s_reportedSt = s_state;
        }
        return;
    }

    /* ----- 未到刹车阈值: 继续转向 ----- */
    s_brakeMs = 0U;

    if ((s_stepMs != 0U) && (Tick_ElapsedMs(s_stepMs) < PT_PERIOD_MS)) {
        return;
    }
    s_stepMs = now;

    /* 按剩余角度选目标角速度, 斜坡过渡防冲击 */
    {
        float mag;
        if (errAbsDeg <= PT_ERR_SLOW_DEG) {
            mag = PT_OMEGA_CREEP_DPS;
            s_state = TC_CREEP;
        } else if (errAbsDeg <= PT_ERR_FAST_DEG) {
            float t = (errAbsDeg - PT_ERR_SLOW_DEG) /
                      (PT_ERR_FAST_DEG - PT_ERR_SLOW_DEG);
            mag = PT_OMEGA_SLOW_DPS + t * (PT_OMEGA_MAX_DPS - PT_OMEGA_SLOW_DPS);
            s_state = TC_DECEL;
        } else {
            mag = PT_OMEGA_MAX_DPS;
            s_state = TC_ACCEL;
        }
        if ((s_finePass > 0U) && (mag > PT_OMEGA_FINE_DPS)) {
            mag = PT_OMEGA_FINE_DPS;
        }
        {
            float maxStep = PT_OMEGA_SLEW_DPS_S * PT_DT_S;
            float targetSigned = mag * (float)s_dir;
            float delta = targetSigned - s_omegaPrev;
            if (delta > maxStep)  { delta = maxStep; }
            if (delta < -maxStep) { delta = -maxStep; }
            s_omegaPrev += delta;
            s_omegaDes   = s_omegaPrev;
        }
    }

    /* 角速度闭环: 目标角速度 -> 左右轮线速度 -> 轮速 PI + 前馈 */
    {
        int32_t cntL = Encoder_GetTotal(ENC_LEFT);
        int32_t cntR = Encoder_GetTotal(ENC_RIGHT);
        int16_t dL = (int16_t)(cntL - s_cntLPrev);
        int16_t dR = (int16_t)(cntR - s_cntRPrev);
        float vL, vR, cpsT, cpsA, raw, v;

        s_cntLPrev = cntL;
        s_cntRPrev = cntR;
        vL = (float)dL * PT_MM_PER_COUNT / PT_DT_S;
        vR = (float)dR * PT_MM_PER_COUNT / PT_DT_S;
        s_omegaAct = (vL - vR) / PT_TRACK_WIDTH_MM * (180.0f / 3.14159265f);

        /* 车身目标角速度换算成轮缘线速度(mm/s) */
        v = s_omegaDes * (3.14159265f / 180.0f) * (PT_TRACK_WIDTH_MM / 2.0f);

        /* 左轮向前, 右轮向后 -> 右转 */
        cpsT =  v / PT_MM_PER_COUNT;
        cpsA = vL / PT_MM_PER_COUNT;
        raw  = TC_VelFeedforward(cpsT) + TC_PidCalc(&s_pidL, cpsT - cpsA);
        pwmL = TC_FloatToPwm(raw);

        cpsT = -v / PT_MM_PER_COUNT;
        cpsA = vR / PT_MM_PER_COUNT;
        raw  = TC_VelFeedforward(cpsT) + TC_PidCalc(&s_pidR, cpsT - cpsA);
        pwmR = TC_FloatToPwm(raw);
    }

    TC_DriveMotors(pwmL, pwmR);
    s_pwmL = pwmL;
    s_pwmR = pwmR;

    /* 堵转检测: 输出已很大但车身几乎不转, 持续 600ms 放弃 */
    if ((TC_Abs((float)pwmL) >= 55.0f || TC_Abs((float)pwmR) >= 55.0f) &&
        (TC_Abs(s_omegaAct) < 4.0f)) {
        if (s_stallMs == 0U) {
            s_stallMs = now;
        } else if (Tick_ElapsedMs(s_stallMs) >= 600U) {
            TC_ReportFinal(TC_ABORT, errX10, turnedX10);
            s_active = 0U;
            s_phase  = 0U;
            s_state  = TC_ABORT;
            Motor_StopAll();
            return;
        }
    } else {
        s_stallMs = 0U;
    }

    stateChanged = (s_state != s_reportedSt) ? 1U : 0U;
    timeToReport = (Tick_ElapsedMs(s_reportMs) >= PT_REPORT_MS) ? 1U : 0U;
    if (stateChanged || timeToReport) {
        TC_ReportLine(s_state, errX10, turnedX10);
        s_reportedSt = s_state;
        s_reportMs   = now;
    }
}

uint8_t TurnCtl_GetState(void)
{
    return (uint8_t)s_state;
}

int32_t TurnCtl_GetOmegaDesX10(void)
{
    return (int32_t)(s_omegaDes * 10.0f);
}

int32_t TurnCtl_GetOmegaActX10(void)
{
    return (int32_t)(s_omegaAct * 10.0f);
}

uint8_t TurnCtl_GetFinePass(void)
{
    return s_finePass;
}
