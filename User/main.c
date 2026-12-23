#include "stm32f10x.h"
#include "Tick.h"
#include "Drive.h"
#include "SpeedLoop.h"
#include "LineSensor.h"
#include "Imu.h"
#include "Encoder.h"
#include "Odometer.h"
#include "Serial.h"
#include "Board.h"
#include "CmdParser.h"

#include "RoutePlan.h"
#include "LineAlign.h"
#include "LineMaskFilter.h"
#include "PatternTrigger.h"
#include "TurnCtl.h"
#include "RaceLog.h"
#include "SprintProfile.h"

/*
 * =====================================================================
 * main —— 上电初始化 + 主循环(5ms 控制拍 / 50ms 日志拍 / 串口命令)
 * ---------------------------------------------------------------------
 * 调度结构:
 *   主循环每次: 喂狗, 解析串口命令
 *   5ms : 按键扫描(PA0 起停) / 传感器+里程更新 / 仲裁 -> 执行
 *   50ms: RaceLog_Line 状态行
 * 仲裁优先级(Arb_Decide):
 *   1. 路线未启动       -> 发车直线(PatternTrigger_StartLineTick)
 *   2. 转弯进行中       -> TurnCtl_Task
 *   3. 保护段内         -> LineAlign_Update(不判触发)
 *   4. 触发窗口         -> LineAlign_Update + 触发判定; 命中则 TurnCtl_Request
 *   5. 兜底超时(非九宫格) -> 按表角度强制转弯, flt=8
 * =====================================================================
 */

#ifndef LF_START_GYRO_CAL
#define LF_START_GYRO_CAL       1     /* 发车时重新校准陀螺零偏 */
#endif
#ifndef REPORT_PERIOD_CFG
#define REPORT_PERIOD_CFG       50U   /* 状态日志周期(ms) */
#endif
#ifndef LF_CONTROL_PERIOD_MS
#define LF_CONTROL_PERIOD_MS    5U    /* 主控制周期(ms) */
#endif
#ifndef SPRINT_LOST_STOP_FRAMES
#define SPRINT_LOST_STOP_FRAMES 10U   /* 最后一段丢线连续帧数, 达到则停车 */
#endif

static uint8_t g_running = 0;

/* 供 CmdParser 判断是否行驶中(行驶中禁止切模式/台架) */
uint8_t Main_IsRunning(void) { return g_running; }

static uint8_t s_sprintLostFrames = 0U;

/* 最近一次仲裁输出, 仅供日志 */
static uint8_t  s_owns      = 0U;
static uint8_t  s_mode      = MODE_START;
static uint8_t  s_flt       = 0U;
static uint8_t  s_curMask   = 0U;

typedef enum {
    ARB_ACT_NONE       = 0,
    ARB_ACT_DASH,           /* 发车直线 */
    ARB_ACT_TURN_TASK,      /* 转弯任务 */
    ARB_ACT_LINE_ALIGN      /* 直线循迹 */
} ArbAct_t;

typedef struct {
    uint8_t owns;
    uint8_t mode;
    uint8_t flt;
    uint8_t act;
} ArbDecision_t;

/* 仲裁: 根据当前状态决定这一拍由谁控制电机 */
static ArbDecision_t Arb_Decide(uint8_t mask)
{
    ArbDecision_t d;
    uint8_t t;

    d.owns = OWN_RP;
    d.mode = MODE_START;
    d.flt  = 0U;
    d.act  = ARB_ACT_NONE;

    /* 路线未启动: 走发车直线 */
    if (!RoutePlan_Active()) {
        d.owns = OWN_TG;
        d.act  = ARB_ACT_DASH;
        return d;
    }

    /* 转弯/预进进行中: 由 TurnCtl 独占 */
    if (TurnCtl_OwnsMotor()) {
        d.owns = OWN_TC;
        d.mode = MODE_TURN;
        d.act  = ARB_ACT_TURN_TASK;
        return d;
    }

    /* 保护段: 只直行, 不判触发 */
    if (RoutePlan_InGuard()) {
        d.owns = OWN_LA;
        d.mode = MODE_GUARD;
        d.act  = ARB_ACT_LINE_ALIGN;
        return d;
    }

    /* 触发窗口: 先按循迹走, 再判灯型 */
    d.owns = OWN_LA;
    d.mode = MODE_WIN;
    d.act  = ARB_ACT_LINE_ALIGN;

    t = PatternTrigger_Update(mask, RoutePlan_PeekTurnX10());
    if (t != TRIG_NONE) {
        if (TurnCtl_Request(RoutePlan_PeekTurnX10(), t) != 0U) {
            d.owns = OWN_TC;
            d.mode = MODE_TURN;
            d.act  = ARB_ACT_TURN_TASK;
        }
        return d;
    }

    /* 兜底: 非九宫格段走过上限仍未触发, 按表角度直接转(flt=8) */
    if ((RoutePlan_IsG9Seg() == 0U) &&
        (RoutePlan_SegDoneMm() > RoutePlan_WindowHiMm())) {
        uint8_t fbType = (RoutePlan_HasAttr(SEG_ATTR_POINT_FB) != 0U)
                         ? TRIG_POINT : TRIG_OTHER;
        d.flt = 8U;
        if (TurnCtl_Request(RoutePlan_PeekTurnX10(), fbType) != 0U) {
            d.owns = OWN_TC;
            d.mode = MODE_TURN;
            d.act  = ARB_ACT_TURN_TASK;
        }
    }
    return d;
}

/* 执行仲裁结果并更新日志状态 */
static void Arb_Execute(ArbDecision_t *d, uint8_t mask)
{
    switch (d->act) {
    case ARB_ACT_DASH:
        if (PatternTrigger_StartLineTick(mask) == 0U) {
            d->owns = OWN_RP;
        }
        break;
    case ARB_ACT_TURN_TASK:
        TurnCtl_Task();
        break;
    case ARB_ACT_LINE_ALIGN:
        LineAlign_Update(mask);
        break;
    default:
        break;
    }
    s_owns = d->owns;
    s_mode = d->mode;
    s_flt  = d->flt;
}

/* 发车: 清台架、重新校准陀螺、复位所有控制模块并按配置开表 */
static void StartFollowing(void)
{
    Cmd_BenchCancel();
    g_running = 1;
    Led_On();

#if (LF_START_GYRO_CAL != 0)
    {
        uint8_t calOk = Imu_CalibrateGyro();
        if (calOk != 0U) {
            Serial_SendString(">> gyro cal ok  bias=");
            Serial_SendInt((int32_t)Imu_GetGyroZBias());
            Serial_SendString("\r\n");
        } else {
            Serial_SendString(">> gyro cal FAIL (imu offline), run anyway\r\n");
        }
    }
#endif

    Odometer_Reset();
    CmdParser_Init();

    RoutePlan_Init();
    LineAlign_Reset();
    PatternTrigger_Init();
    TurnCtl_Init();
    RaceLog_Init();
    SprintProfile_Reset();
    SpeedLoop_Reset();

    /* GQ/GH 起点模式不需要撞线: 直接开表 */
    if (RoutePlan_GetDashArmed() == 0U) {
        PatternTrigger_SetArmed(0U);
        RoutePlan_Start();
    }

    s_owns = 0U;
    s_mode = MODE_START;
    s_flt  = 0U;
    s_sprintLostFrames = 0U;

    RaceLog_Config();
    RaceLog_Legend();
    RaceLog_Start();

    Serial_SendString(">> start\r\n");
}

/* 停车: 终止转弯、终止路线、停电机 */
static void StopFollowing(void)
{
    TurnCtl_Abort();
    RoutePlan_Abort();
    g_running = 0;
    Led_Off();
    Drive_Stop();
    Serial_SendString(">> stop\r\n");
}

static void ReportResetCause(void)
{
    Serial_SendString("reset: ");
    switch (Board_GetResetCause()) {
    case BOARD_RESET_WATCHDOG: Serial_SendString("WATCHDOG\r\n"); break;
    case BOARD_RESET_SOFTWARE: Serial_SendString("SOFTWARE\r\n"); break;
    case BOARD_RESET_POWERON:  Serial_SendString("POWER-ON\r\n"); break;
    default:                   Serial_SendString("UNKNOWN\r\n"); break;
    }
}

static void ReportImuInitResult(void)
{
    if (Imu_GetStatus() == IMU_STATUS_ONLINE) {
        Serial_SendString("found 0x");
        Serial_SendHex(Imu_GetAddress(), 2);
        Serial_SendString(" (WHO_AM_I=0x");
        Serial_SendHex(Imu_GetWhoAmI(), 2);
        Serial_SendString("), gyro calib done\r\n");
    } else {
        Serial_SendString("NOT FOUND (tried 0x70/0x68/0x69/0x38/0x71/0x72)\r\n");
    }
}

int main(void)
{
    uint32_t controlTick;
    uint32_t reportTick;
    uint32_t keyTick;

    /* ----- 上电初始化 ----- */
    Tick_Init();
    Serial_Init();
    Board_Init();
    Encoder_Init();
    Odometer_Init();
    Odometer_SetScale(1000);
    Imu_Init();
    LineSensor_Init();
    Drive_Init();
    SpeedLoop_Init();

    RoutePlan_Init();
    LineAlign_Init();
    PatternTrigger_Init();
    TurnCtl_Init();
    RaceLog_Init();
    SprintProfile_Reset();
    CmdParser_Init();

    /* ----- 开机信息与当前配置 ----- */
    Serial_SendString("\r\n=== 2WD Line Follower V4 (BT mode switch) ===\r\n");
    Serial_SendString("V4: r1..r4=镜像走法 l1..l4=非镜像走法 (数字=①468/②248/③138/④349, 全程起步)\r\n");
    Serial_SendString("    tg=跳格 gq=格前 gh=格后 (单独命令, 只改起点; 停车态发, 下次发车生效)\r\n");
    {
        static const char *s_wayName[5] = { "?", "①468", "②248", "③138", "④349" };
        static const char *s_startName[4] = { "FULL(全程)", "SKIP(跳格)", "GQ(格前)", "GH(格后)" };
        uint8_t w = RoutePlan_GetWay();
        uint8_t st = RoutePlan_GetStart();
        Serial_SendString("BOOT MODE: mirror=");
        Serial_SendString(RoutePlan_GetMirror() ? "ON" : "OFF");
        Serial_SendString(" way=");
        Serial_SendString(s_wayName[(w <= 4U) ? w : 0U]);
        Serial_SendString(" start=");
        Serial_SendString(s_startName[(st <= 3U) ? st : 0U]);
        Serial_SendString(" (default; override by BT cmd)\r\n");
    }
    Serial_SendString("Cmd: r/l+数字(走法) tg/gq/gh(起点) k(状态) kz1/kz0 km1/km0 tn<角度> sp1/sp0\r\n");
    Serial_SendString("Bench(only when stopped): xb<L>,<R>=drive% -100..100, x0=stop, xe=enc raw/delta/total\r\n");
    Serial_SendString("DRIVE: 2WD (rear wheels only) + front caster\r\n");
    ReportResetCause();
    ReportImuInitResult();

    Serial_SendString("press PA0 to start/stop\r\n");

    Drive_Stop();
    Led_Off();

    Board_WatchdogInit();

    controlTick = Tick_GetMs();
    reportTick  = Tick_GetMs();
    keyTick     = Tick_GetMs();

    /* ----- 主循环 ----- */
    while (1) {
        Board_WatchdogKick();
        CmdParser_Update();

        /* 按键扫描(5ms 一次, 下降沿触发) */
        if (Tick_TimeoutMs(keyTick, 5U)) {
            uint8_t event = Board_KeyScan();
            keyTick = Tick_GetMs();

            if (event == KEY_EVENT_PRESS) {
                if (g_running == 0) {
                    StartFollowing();
                } else {
                    StopFollowing();
                }
            }
        }

        /* 控制拍 */
        if (Tick_TimeoutMs(controlTick, LF_CONTROL_PERIOD_MS)) {
            controlTick += LF_CONTROL_PERIOD_MS;
            /* 落后超过一拍: 重新对时, 不追补 */
            if (Tick_ElapsedMs(controlTick) > LF_CONTROL_PERIOD_MS) {
                controlTick = Tick_GetMs();
            }

            Drive_BeginTick();

            Imu_Update();
            Odometer_NotifyCommanded(Drive_GetLeft(), Drive_GetRight());
            Odometer_Update();
            s_curMask = LineMaskFilter_Apply(LineSensor_ReadAll());

            if (g_running) {
                /* 最后一段(冲刺)连续丢线 -> 认定已冲过终点, 停车 */
                if ((RoutePlan_Active() != 0U) && (RoutePlan_IsLastSeg() != 0U)) {
                    if (s_curMask == 0U) {
                        if (s_sprintLostFrames < (uint8_t)SPRINT_LOST_STOP_FRAMES) {
                            s_sprintLostFrames++;
                        }
                    } else {
                        s_sprintLostFrames = 0U;
                    }
                    if (s_sprintLostFrames >= (uint8_t)SPRINT_LOST_STOP_FRAMES) {
                        Serial_SendString("\r\n>> sprint lost, stop\r\n");
                        StopFollowing();
                    }
                } else {
                    s_sprintLostFrames = 0U;
                }
            }

            if (g_running) {
                ArbDecision_t d = Arb_Decide(s_curMask);
                Arb_Execute(&d, s_curMask);
            } else {
                /* 停车态: 台架模式由命令直接写电机, 否则持续停转 */
                if (Cmd_BenchActive() == 0U) {
                    Drive_Stop();
                }
                s_owns = 0U;
                s_mode = MODE_START;
                s_flt  = 0U;
            }
        }

        /* 日志拍 */
        if (Tick_TimeoutMs(reportTick, (uint32_t)REPORT_PERIOD_CFG)) {
            reportTick = Tick_GetMs();
            if (g_running) {
                RaceLog_Line(s_curMask, s_owns, s_mode, s_flt);
            }
        }

        Board_LedRefresh();
    }
}
