#include "PatternTrigger.h"
#include "LineSensor.h"
#include "RoutePlan.h"
#include "Drive.h"
#include "Tick.h"
#include "Serial.h"
#include "Imu.h"
#include "Odometer.h"

/*
 * 灯型识别: 把 8 位巡线掩码分类成触发类型, 并按当前段属性位选择判据。
 * 判据优先级与旧段号 if-else 链完全一致:
 *   OPEN_AFTER -> OPEN_G9 -> G9 -> RUN3_DIAG4 -> RUN3_DIAG -> MID3
 *   -> DIAG45 -> NO_LAMP -> WAIT_LOST -> RUN3_R90 -> 通用(丢线/多灯/等待)
 */

/* ============================== 内部状态 ============================== */
static uint8_t  s_trigType    = TRIG_NONE;
static uint8_t  s_trigHold    = 0U;      /* 同一候选类型连续出现的帧数 */
static uint8_t  s_lastSeg     = 0xFFU;   /* 段号变化时清空确认计数 */

/* 发车直线状态 */
static uint8_t  s_dashArmed   = 1U;      /* 布防 */
static uint8_t  s_dashActive  = 0U;      /* 直线行驶中 */
static uint8_t  s_dashHit     = 0U;      /* 已压到终点线 */
static uint32_t s_dashStartMs = 0U;
static uint32_t s_dashHitMs   = 0U;
static int32_t  s_dashHitMm   = 0;
static int32_t  s_dashYaw0    = 0;       /* 出发航向 */

/* ============================== 灯型判据 ============================== */
static uint8_t Trig_CountActive(uint8_t m)
{
    return LineSensor_CountActive(m);
}

/* 直角: 中间两灯同时亮且总数 >= 4, 或整侧全亮(0xF0 右半 / 0x0F 左半) */
static uint8_t Trig_IsRight90Shape(uint8_t m)
{
    uint8_t mid = (uint8_t)((m & 0x18U) == 0x18U);
    uint8_t n   = LineSensor_CountActive(m);

    return (uint8_t)((mid && (n >= 4U)) || (m == 0xF0U) || (m == 0x0FU));
}

/* 九宫格内的直角判据更宽: 任意连续 3 灯(低/高三灯 0x07/0xE0)也算 */
static uint8_t Trig_IsG9Right90Shape(uint8_t m)
{
    if (Trig_IsRight90Shape(m)) {
        return 1U;
    }
    if ((m & 0x07U) == 0x07U) {
        return 1U;
    }
    if ((m & 0xE0U) == 0xE0U) {
        return 1U;
    }
    return 0U;
}

/* 是否存在连续 3 灯 */
static uint8_t Trig_IsRun3(uint8_t m)
{
    uint8_t i;
    for (i = 0U; i < 6U; i++) {
        uint8_t win = (uint8_t)(0x07U << i);
        if ((m & win) == win) {
            return 1U;
        }
    }
    return 0U;
}

/* 中间三连灯: 345(0x1C) 或 456(0x38) */
static uint8_t Trig_IsMid3(uint8_t m)
{
    return (uint8_t)((((m & 0x1CU) == 0x1CU) || ((m & 0x38U) == 0x38U)) ? 1U : 0U);
}

/* 是否存在连续 4 灯 */
static uint8_t Trig_IsRun4(uint8_t m)
{
    uint8_t i;
    for (i = 0U; i < 5U; i++) {
        uint8_t win = (uint8_t)(0x0FU << i);
        if ((m & win) == win) {
            return 1U;
        }
    }
    return 0U;
}

/* ============================== 生命周期 ============================== */
void PatternTrigger_Init(void)
{
    PatternTrigger_Reset();
    s_dashArmed   = 1U;
    s_dashActive  = 0U;
    s_dashHit     = 0U;
    s_dashStartMs = 0U;
    s_dashHitMs   = 0U;
    s_dashHitMm   = 0;
}

void PatternTrigger_Reset(void)
{
    s_trigType = TRIG_NONE;
    s_trigHold = 0U;
    s_lastSeg  = 0xFFU;
}

/* ============================== 触发判定 ============================== */
uint8_t PatternTrigger_Update(uint8_t mask, int32_t nextTurnX10)
{
    uint8_t  n = Trig_CountActive(mask);
    uint8_t  candidate = TRIG_NONE;
    uint8_t  curSeg = RoutePlan_GetSegIndex();
    uint32_t attr = RoutePlan_CurAttr();

    (void)nextTurnX10;

    /* 换段: 清空上一段的确认状态 */
    if (curSeg != s_lastSeg) {
        s_lastSeg  = curSeg;
        s_trigType = TRIG_NONE;
        s_trigHold = 0U;
    }

    if ((attr & SEG_ATTR_OPEN_AFTER) != 0U) {
        /* 格后起步段: 只认直角 */
        candidate = Trig_IsRight90Shape(mask) ? TRIG_RIGHT90 : TRIG_NONE;
    } else if ((attr & SEG_ATTR_OPEN_G9) != 0U) {
        /* 格前起步段: >= 3 灯按梯形路口处理 */
        candidate = (n >= 3U) ? TRIG_TRAPEZOID : TRIG_NONE;
    } else if ((attr & SEG_ATTR_G9) != 0U) {
        /* 九宫格: 出格段只认直角; 格内全黑=梯形, 宽直角=右90 */
        if ((attr & SEG_ATTR_G9_EXIT) != 0U) {
            candidate = Trig_IsRight90Shape(mask) ? TRIG_RIGHT90 : TRIG_NONE;
        } else if (LineSensor_IsAllBlack(mask) != 0U) {
            candidate = TRIG_TRAPEZOID;
        } else if (Trig_IsG9Right90Shape(mask)) {
            candidate = TRIG_RIGHT90;
        } else {
            candidate = TRIG_NONE;
        }
    } else if ((attr & SEG_ATTR_RUN3_DIAG4) != 0U) {
        /* 连续 4 灯(或侧边三连灯) -> 45° */
        candidate = (Trig_IsRun4(mask) || ((mask & 0x07U) == 0x07U) ||
                     ((mask & 0xE0U) == 0xE0U)) ? TRIG_DIAG45 : TRIG_NONE;
    } else if ((attr & SEG_ATTR_RUN3_DIAG) != 0U) {
        /* 连续 3 灯 -> 45° */
        candidate = Trig_IsRun3(mask) ? TRIG_DIAG45 : TRIG_NONE;
    } else if ((attr & SEG_ATTR_MID3) != 0U) {
        /* 只认中间三连灯 -> 45° */
        candidate = Trig_IsMid3(mask) ? TRIG_DIAG45 : TRIG_NONE;
    } else if ((attr & SEG_ATTR_DIAG45) != 0U) {
        /* 45° 灯型: 掩码 0x30 / 0x0C, 允许时任意 3 灯 */
#if (DIAG45_ALLOW_3LAMP != 0U)
        if ((mask == (uint8_t)DIAG45_MASK) || (mask == 0x0CU) || (n == 3U)) {
#else
        if ((mask == (uint8_t)DIAG45_MASK) || (mask == 0x0CU)) {
#endif
            candidate = TRIG_DIAG45;
        } else {
            candidate = TRIG_NONE;
        }
    } else if ((attr & SEG_ATTR_NO_LAMP) != 0U) {
        /* 不认灯型, 只等里程兜底 */
        candidate = TRIG_NONE;
    } else if ((attr & SEG_ATTR_WAIT_LOST) != 0U) {
        /* 必须真丢线(全灭)才触发 */
        candidate = (n == 0U) ? TRIG_OTHER : TRIG_NONE;
    } else if ((attr & SEG_ATTR_RUN3_R90) != 0U) {
        /* 连续 4 灯 -> 右 90° */
        candidate = Trig_IsRun4(mask) ? TRIG_RIGHT90 : TRIG_NONE;
    } else if (n == 0U) {
        /* 通用规则: 全灭 = 丢线 */
        candidate = TRIG_OTHER;
    } else if (n >= 3U) {
        /* 通用规则: >= 3 灯按形状分直角/其他; 1~2 灯等待 */
        candidate = Trig_IsRight90Shape(mask) ? TRIG_RIGHT90 : TRIG_OTHER;
    } else {
        candidate = TRIG_NONE;
    }

    if (candidate == TRIG_NONE) {
        s_trigHold = 0U;
        s_trigType = TRIG_NONE;
        return TRIG_NONE;
    }

    if (candidate == s_trigType) {
        if (s_trigHold < 255U) {
            s_trigHold++;
        }
    } else {
        s_trigType = candidate;
        s_trigHold = 1U;
    }

    {
        /* 九宫格内部(不含出格段)确认帧数更长, 其它段用 TG_HOLD_FRAMES */
        uint8_t isG9Inner = (uint8_t)(((attr & SEG_ATTR_G9) != 0U) &&
                                      ((attr & SEG_ATTR_G9_EXIT) == 0U));
        uint8_t need = (isG9Inner != 0U)
                       ? (uint8_t)TG_HOLD_FRAMES_G9
                       : (uint8_t)TG_HOLD_FRAMES;
        if (s_trigHold >= need) {
            /* 刚好达到确认帧数的那一拍打印一次日志 */
            if (s_trigHold == need) {
                uint8_t i;
                Serial_SendString("[PT] TRIG seg=");
                Serial_SendInt((int32_t)curSeg);
                Serial_SendString(" sd=");
                Serial_SendInt(RoutePlan_SegDoneMm());
                Serial_SendString(" S8=");
                for (i = 0U; i < 8U; i++) {
                    Serial_SendByte((mask & (uint8_t)(1U << i)) ? '1' : '0');
                }
                Serial_SendString(" n=");
                Serial_SendInt((int32_t)n);
                Serial_SendString(" hold=");
                Serial_SendInt((int32_t)s_trigHold);
                Serial_SendString(" need=");
                Serial_SendInt((int32_t)need);
                Serial_SendString("\r\n");
            }
            return s_trigType;
        }
    }
    return TRIG_NONE;
}

uint8_t PatternTrigger_GetType(void) { return s_trigType; }
uint8_t PatternTrigger_GetHold(void) { return s_trigHold; }

/* ============================== 发车直线 ============================== */
void PatternTrigger_SetArmed(uint8_t en)
{
    s_dashArmed = (en != 0U) ? 1U : 0U;
    if (s_dashArmed == 0U) {
        s_dashActive  = 0U;
        s_dashHit     = 0U;
        s_dashStartMs = 0U;
        s_dashHitMs   = 0U;
        s_dashHitMm   = 0;
        Drive_Stop();
    }
}

uint8_t PatternTrigger_GetArmed(void) { return s_dashArmed; }

uint8_t PatternTrigger_GetDashPhase(void)
{
    uint8_t dz = 0U;
    if (s_dashArmed != 0U)  { dz = 1U; }
    if (s_dashActive != 0U) { dz = 2U; }
    if (s_dashHit != 0U)    { dz = 3U; }
    return dz;
}

/* 发车直线一拍: 按斜坡给 PWM, 陀螺仪保持航向, 压线后走满 START_CROSS_MM 再开表 */
uint8_t PatternTrigger_StartLineTick(uint8_t sensorMask)
{
    uint32_t elapsed;

    if (s_dashArmed == 0U) {
        return 0U;
    }

    if (s_dashActive == 0U) {
        s_dashActive  = 1U;
        s_dashHit     = 0U;
        s_dashStartMs = Tick_GetMs();
        s_dashHitMs   = 0U;
        s_dashHitMm   = 0;
        s_dashYaw0    = Imu_GetYawX10();
        Serial_SendString(">> dash: straight to finish line\r\n");
    }

    elapsed = Tick_ElapsedMs(s_dashStartMs);
    {
        /* PWM: 前 START_RAMP_MS 从 START_PWM 线性升到 START_RAMP_PWM */
        int32_t dashPwm = (int32_t)START_RAMP_PWM;
        if ((START_RAMP_MS > 0U) && (elapsed < (uint32_t)START_RAMP_MS)) {
            dashPwm = (int32_t)START_PWM
                    + ((int32_t)START_RAMP_PWM - (int32_t)START_PWM)
                      * (int32_t)elapsed / (int32_t)START_RAMP_MS;
        }

        {
            int16_t steer = 0;
#if (DASH_HS_EN != 0)
            /* 航向偏差 > 死区时按比例差速修正, 幅度受最大绝对值与相对 PWM 百分比双重限制 */
            if (Imu_GetStatus() == IMU_STATUS_ONLINE) {
                int32_t yerr = Imu_GetYawX10() - s_dashYaw0;
                if ((yerr > (int32_t)DASH_HS_DB_X10) || (yerr < -(int32_t)DASH_HS_DB_X10)) {
                    int32_t s = -(yerr * (int32_t)DASH_HS_KP_X10) / 100;
                    int32_t lim = dashPwm * (int32_t)DASH_HS_REL_PCT / 100;
                    if (lim > (int32_t)DASH_HS_STEER_MAX) { lim = (int32_t)DASH_HS_STEER_MAX; }
                    if (lim < 1) { lim = 1; }
                    if (s > lim)       { s = lim; }
                    else if (s < -lim) { s = -lim; }
                    steer = (int16_t)s;
                }
            }
#endif
            Drive_NoteSource(DRV_SRC_DASH);
            {
                /* 右轮偏置按当前 PWM 相对于 START_RAMP_PWM 等比缩放 */
                int32_t biasEff = ((int32_t)DASH_R_BIAS * dashPwm + ((int32_t)START_RAMP_PWM / 2))
                                  / (int32_t)START_RAMP_PWM;
                int32_t lw = dashPwm + (int32_t)steer;
                int32_t rw = dashPwm - (int32_t)steer - biasEff;
                if (lw < 0) { lw = 0; }
                if (rw < 0) { rw = 0; }
                Drive_SetWheel((int16_t)lw, (int16_t)rw);
            }
        }
    }

    /* 首次全黑 = 压到终点线 */
    if (s_dashHitMs == 0U) {
        if (LineSensor_IsAllBlack(sensorMask) != 0U) {
            s_dashHit   = 1U;
            s_dashHitMs = Tick_GetMs();
            s_dashHitMm = Odometer_GetMm();
            Serial_SendString(">> dash: hit finish line\r\n");
        }
    }

    if (s_dashHitMs != 0U) {
        /* 压线后继续走满 START_CROSS_MM 或超时才开表 */
        int32_t crossMm = Odometer_GetMm() - s_dashHitMm;
        if ((crossMm >= (int32_t)START_CROSS_MM) ||
            (Tick_ElapsedMs(s_dashHitMs) > (uint32_t)START_CROSS_TIMEOUT_MS)) {
            s_dashArmed   = 0U;
            s_dashActive  = 0U;
            s_dashHit     = 0U;
            s_dashStartMs = 0U;
            s_dashHitMs   = 0U;
            s_dashHitMm   = 0;
            Serial_SendString(">> dash crossed -> START FINAL ROUTE\r\n");
            RoutePlan_Start();
            return 0U;
        }
    } else if (elapsed > (uint32_t)START_TIMEOUT_MS) {
        /* 总超时: 停车并照样开表, 避免卡死在发车段 */
        Drive_Stop();
        s_dashArmed   = 0U;
        s_dashActive  = 0U;
        s_dashHit     = 0U;
        s_dashStartMs = 0U;
        s_dashHitMs   = 0U;
        Serial_SendString(">> dash timeout -> START FINAL ROUTE anyway\r\n");
        RoutePlan_Start();
        return 0U;
    }
    return 1U;
}
