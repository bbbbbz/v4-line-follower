/*
 * =====================================================================
 * TurnCtl.c —— M4 转弯（V2 四模块重构）
 * 由 PrecisionTurn.c (V1) 的 PT_RouteStep 全套平移而来。
 * 职责：接收"转多少度"，闭环转准。包含触发后的前进预留(见 TurnCtl.h 预进宏)。
 * =====================================================================
 */

#include "TurnCtl.h"
#include "PatternTrigger.h"   /* TRIG_RIGHT90 / TRIG_OTHER */
#include "Imu.h"
#include "Encoder.h"
#include "Drive.h"
#include "Motor.h"
#include "LineSensor.h"
#include "RoutePlan.h"
#include "LineAlign.h"      /* V1.11: 预进走速度环, 目标同直行 LA_BASE_SPEED */
#include "Tick.h"
#include "Serial.h"

/* ---------------- 内部状态 ---------------- */
static TC_PID_t   s_pidL, s_pidR;       /* 内环左右轮速度 PI */
static int8_t     s_dir        = 1;     /* +1右 -1左 */
static int32_t    s_targetX10  = 0;     /* 目标转角(0.1°, 正值) */
static int32_t    s_yawStart   = 0;     /* 起转 yaw */
static float      s_omegaPrev  = 0.0f;
static float      s_omegaDes   = 0.0f;
static float      s_omegaAct   = 0.0f;
static uint32_t   s_startMs    = 0U;
static uint32_t   s_brakeMs    = 0U;
static uint32_t   s_stepMs     = 0U;
static uint32_t   s_reportMs   = 0U;
static TC_State_t s_state      = TC_IDLE;
static TC_State_t s_reportedSt = TC_IDLE;
static int32_t    s_peakOver   = 0;
static int32_t    s_peakTurn   = 0;
static int16_t    s_pwmL = 0, s_pwmR = 0;
static float      s_brakeThr   = 0.0f;
static int32_t    s_brkStartTurn = 0;
static float      s_brkW       = 0.0f;
static float      s_aEst       = 0.0f;
static uint8_t    s_stillCnt   = 0U;
static uint8_t    s_finePass   = 0U;
static int32_t    s_cntLPrev = 0, s_cntRPrev = 0;
static uint8_t    s_active     = 0U;
static int32_t    s_remainX10  = 0;
static uint32_t   s_stallMs    = 0U;

/* 预进阶段状态 */
static uint8_t    s_phase      = 0U;    /* 0闲 1预进(直角) 2等丢线(其他) 3转中 */
static uint8_t    s_trigType   = 0U;    /* 本次转弯触发类型 */
static int32_t    s_advStartL  = 0, s_advStartR = 0;
static uint32_t   s_advStartMs = 0U;
static int32_t    s_lostStartL = 0, s_lostStartR = 0;  /* 等丢线阶段起点(丢线后重置) */
static uint8_t    s_lostSeen   = 0U;    /* 等丢线阶段是否已看到丢线 */

/* ---------------- 内部工具 ---------------- */

static float TC_Abs(float x) { return (x >= 0.0f) ? x : -x; }

/*
 * 预进完成 / 丢线后预进完成, 统一从这里进"转中":
 * 重置转角基准、计时、编码器差速基准, phase=3, state=ACCEL。
 * (V3 净身: phase1 与 phase2 两处逐字重复的初始化抽到这里)
 */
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

static float TC_Clamp(float x, float lo, float hi)
{
    if (x < lo) { return lo; }
    if (x > hi) { return hi; }
    return x;
}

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

/* 速度前馈 */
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

static void TC_BrakeMotors(void)
{
    /* 观测：本拍是 TurnCtl 在刹车 */
    Drive_NoteSource(DRV_SRC_TCBRAKE);
    Motor_BrakeAll();
}

/* 预进直行 (V1.11): 走速度环。
 * 2026-12-17 V1.115: 预进段用 LA_APPROACH_SPEED; 速度环在预进阶段不挂起
 * (SpeedLoop 只在 IsTurning 让路)。
 * 2026-12-17 16:15 方案B: remainMm <= TURN_PREADV_TAPER_MM 时目标降到
 * TURN_PREADV_TAPER_SPEED(18), 起转前把速度压回旧 18 速水平, 消除 36 速预进
 * 多走的 1~2.5cm; 传大值(还没到量距阶段)即不减速。 */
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

/* 死区补偿后写电机 */
static void TC_DriveMotors(int16_t pwmL, int16_t pwmR)
{
    /* 观测：本拍是 TurnCtl PT 闭环在写电机 */
    Drive_NoteSource(DRV_SRC_TCTURN);
    if (pwmL > 0 && pwmL < PT_PWM_DEADBAND) { pwmL = PT_PWM_DEADBAND; }
    if (pwmL < 0 && pwmL > -PT_PWM_DEADBAND) { pwmL = -PT_PWM_DEADBAND; }
    if (pwmR > 0 && pwmR < PT_PWM_DEADBAND) { pwmR = PT_PWM_DEADBAND; }
    if (pwmR < 0 && pwmR > -PT_PWM_DEADBAND) { pwmR = -PT_PWM_DEADBAND; }
    Motor_Set(DRV_CH_LEFT,  pwmL);
    Motor_Set(DRV_CH_RIGHT, pwmR);
}

/* 路线模式逐拍上报 */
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

/* 测量当前角速度（编码器差速） */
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

/* 预进/等丢线阶段累计前进距离（mm，两轮平均） */
static float TC_AdvMm(int32_t startL, int32_t startR)
{
    int32_t dL = (int32_t)(Encoder_GetTotal(ENC_LEFT)  - startL);
    int32_t dR = (int32_t)(Encoder_GetTotal(ENC_RIGHT) - startR);
    if (dL < 0) { dL = -dL; }
    if (dR < 0) { dR = -dR; }
    return (float)(dL + dR) * 0.5f * PT_MM_PER_COUNT;
}

/* ---------------- 公共接口 ---------------- */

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

/*
 * 请求一次转弯。angleX10 带符号(正=右负=左)，trigType = TRIG_RIGHT90/TRIG_OTHER。
 * 只允许触发模块调用。返回 1=已接管，0=失败(IMU 离线/忙)。
 */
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

    /* 预进阶段初始化 */
    s_advStartL  = Encoder_GetTotal(ENC_LEFT);
    s_advStartR  = Encoder_GetTotal(ENC_RIGHT);
    s_advStartMs = Tick_GetMs();
    s_lostStartL = 0;
    s_lostStartR = 0;
    s_lostSeen   = 0U;
    if (trigType == TRIG_POINT) {
        /* 定点兜底(出盒段1 15cm->135°): 里程已走到位, 立即转, 不预进
         * 2026-12-17 修: 这里必须是 3(转中), 不是 0(闲)。
         * 速度环靠 TurnCtl_IsTurning()==(active && phase==3) 才让路;
         * 填 0 时速度环照写电机, 与 TC 的转圈 PWM 互相覆盖, 车直着冲
         * (日志: slt=82 两轮 sla=80 同时 pwm=30,-100, 2.4s 才转 93°)。 */
        s_phase    = 3U;
        s_yawStart = Imu_GetYawX10();
        s_startMs  = Tick_GetMs();
        s_state    = TC_ACCEL;
    } else if ((trigType == TRIG_RIGHT90) || (trigType == TRIG_DIAG45) ||
               (trigType == TRIG_TRAPEZOID)) {
        /* 灯型触发(直角 / 出盒段0 的 S5S6 45° / V2.1 梯形路口全亮):
         * 传感器在车头前 142.5mm(2026-12-15 新车), 从触发点走满 TURN_*_ADV_MM 再转 */
        s_phase = 1U;
    } else {
        s_phase = 2U;    /* 等丢线: 先直行到丢线 */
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

/*
 * 每拍（5ms）由 main 调用。内部含触发后预进（分两类时序）与 PT 闭环（10ms 节流）。
 */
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

    /* ---- 阶段 1/2: 预进（45°走106；90°走94；丢线先等丢线再走83, 2026-12-16 下调） ---- */
    if (s_phase == 1U) {
        /* 有灯型触发: 45°走 TURN_DIAG45_ADV_MM(106), 90°走 TURN_PRE_ADV_MM(104)。
         * 2026-12-11 分开; 2026-12-15 前视 51.5->142.5mm 统一 +91 平移。 */
        float mm = TC_AdvMm(s_advStartL, s_advStartR);
        float advTarget = (s_trigType == TRIG_DIAG45)
                          ? (float)TURN_DIAG45_ADV_MM : (float)TURN_PRE_ADV_MM;
        /* V3: 本段额外预进量从路线表 advAddMm 列读(2026-12-12 用户定的那一段
         * 走 M型 连续3灯 -> TRIG_DIAG45, 基准 106mm, 额外 +33mm), 不再写死段号。 */
        advTarget += (float)RoutePlan_CurAdvAddMm();
        if ((mm >= advTarget) ||
            (Tick_ElapsedMs(s_advStartMs) >= (uint32_t)TURN_PRE_ADV_TIMEOUT_MS)) {
            /* 预进完成, 重置转角基准, 进入转中 */
            TC_EnterTurn(yawX10, now);
            Serial_SendString("\r\n[TC] PREADV done mm=");
            Serial_SendInt((int32_t)mm);
            Serial_SendString("\r\n");
        } else {
            /* 保持直行速度(走速度环); 末段按剩余里程减速 */
            TC_PreAdvanceDrive(advTarget - mm);
            return;
        }
    } else if (s_phase == 2U) {
        /* 其他: 先直行到丢线(0灯), 从丢线点起再走 TURN_LOST_ADV_MM(现 83mm) */
        uint8_t mask = LineSensor_ReadAll();
        if (s_lostSeen == 0U) {
            /* 还在等丢线 */
            if (mask == 0U) {
                s_lostSeen   = 1U;
                s_lostStartL = Encoder_GetTotal(ENC_LEFT);
                s_lostStartR = Encoder_GetTotal(ENC_RIGHT);
                s_advStartMs = now;
            } else if ((Tick_ElapsedMs(s_advStartMs) >= (uint32_t)TURN_PRE_ADV_TIMEOUT_MS) ||
                       (TC_AdvMm(s_advStartL, s_advStartR) >= (float)TURN_PRE_ADV_MAX_MM)) {
                /* 兜底: 超时/超距仍未丢线, 直接进转弯 (flt=9) */
                s_lostSeen   = 1U;
                s_lostStartL = Encoder_GetTotal(ENC_LEFT);
                s_lostStartR = Encoder_GetTotal(ENC_RIGHT);
                s_advStartMs = now;
            } else {
                TC_PreAdvanceDrive(9999.0f);   /* 还没到丢线点, 不减 */
                return;
            }
        }
        /* 已丢线: 从丢线点起走满 TURN_LOST_ADV_MM + 本段 advAddMm(有符号)
         * (2026-12-14: phase2 也读段表 advAddMm, 与 phase1 对齐; SEG3 填 -10 -> 83-10=73mm) */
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
                TC_PreAdvanceDrive(advTarget - mm);   /* 丢线后预进末段同样减速 */
                return;
            }
        }
    }

    /* ---- 阶段 3: 转中（PT 闭环） ---- */

    /* 角度反馈: 沿转向投影, 峰值保持挡启动反冲尖峰 */
    turnedX10 = (int32_t)s_dir * (yawX10 - s_yawStart);
    if (turnedX10 < 0) { turnedX10 = 0; }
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

    /* 超时保护 */
    if (Tick_ElapsedMs(s_startMs) > PT_ROUTE_TIMEOUT_MS) {
        TC_ReportFinal(TC_ABORT, errX10, turnedX10);
        s_active = 0U;
        s_phase  = 0U;
        s_state  = TC_ABORT;
        Motor_StopAll();
        return;
    }

    /* 预测刹车门限: 滑行角 = ω²/(2a) */
    {
        float w = TC_Abs(s_omegaAct);
        float coastDeg;
        if (s_aEst < 1.0f) { s_aEst = PT_BRAKE_DECEL_DPS2; }
        coastDeg = (w * w) / (2.0f * s_aEst * PT_BRAKE_PRED_A_FACTOR);
        if (coastDeg > PT_BRAKE_COAST_MAX_DEG) { coastDeg = PT_BRAKE_COAST_MAX_DEG; }
        s_brakeThr = PT_BRAKE_BASE_DEG + coastDeg;
    }

    /* 刹车段 */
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

        /* 刹车期间测速(10ms 一拍) */
        if ((s_stepMs == 0U) || (Tick_ElapsedMs(s_stepMs) >= PT_PERIOD_MS)) {
            s_omegaAct = TC_MeasureOmega();
            s_stepMs = now;
        }

        /* 松手条件: 车体真停住(陀螺判停, 编码器打滑骗不了) */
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

            /* 判停存疑保护 */
            {
                int32_t absE = (errX10 < 0) ? -errX10 : errX10;
                if ((absE > (int32_t)(PT_FINE_TRIM_MAX_DEG * 10.0f)) &&
                    (Tick_ElapsedMs(s_brakeMs) < PT_BRAKE_MAX_MS)) {
                    s_stillCnt = 0U;
                    return;
                }
            }

#if (PT_BRAKE_A_LEARN_EN != 0)
            /* 刹车减速度自学习 */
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

            /* 残差修正: 欠冲超过 PT_FINE_TRIM_DEG 就低速补一段(最多 2 次) */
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

            TC_ReportFinal(TC_DONE, errX10, turnedX10);
            s_active = 0U;
            s_state  = TC_DONE;
            s_phase  = 0U;
            Motor_StopAll();
            /* 转弯完成, 交还路线表 */
            RoutePlan_Advance();
            return;
        }
        if (s_state != s_reportedSt) {
            TC_ReportLine(s_state, errX10, turnedX10);
            s_reportedSt = s_state;
        }
        return;
    }

    s_brakeMs = 0U;

    /* 10ms 节流 */
    if ((s_stepMs != 0U) && (Tick_ElapsedMs(s_stepMs) < PT_PERIOD_MS)) {
        return;
    }
    s_stepMs = now;

    /* 外环梯形规划 */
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

    /* 编码器测速 + 串级 PID */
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

        v = s_omegaDes * (3.14159265f / 180.0f) * (PT_TRACK_WIDTH_MM / 2.0f);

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

    /* 堵转保护 */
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

    /* 上报 */
    stateChanged = (s_state != s_reportedSt) ? 1U : 0U;
    timeToReport = (Tick_ElapsedMs(s_reportMs) >= PT_REPORT_MS) ? 1U : 0U;
    if (stateChanged || timeToReport) {
        TC_ReportLine(s_state, errX10, turnedX10);
        s_reportedSt = s_state;
        s_reportMs   = now;
    }
}

/* ---------------- 日志观测 getter（不参与控制） ---------------- */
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
