#include "RaceLog.h"
#include "Serial.h"
#include "Tick.h"
#include "LineSensor.h"
#include "Imu.h"
#include "Odometer.h"
#include "Drive.h"
#include "RoutePlan.h"
#include "LineAlign.h"
#include "PatternTrigger.h"
#include "TurnCtl.h"
#include "SpeedLoop.h"

/* 周期状态行格式固定, 上位机按 "key=value" 解析; 改字段顺序会破坏日志解析。 */

void RaceLog_Init(void)
{
    /* 预留初始化钩子, 当前无状态 */
}

void RaceLog_Event(const char *s)
{
    Serial_SendString("\r\n>> ");
    Serial_SendString(s);
    Serial_SendString("\r\n");
}

static const char *RaceLog_OwnsStr(uint8_t owns)
{
    switch (owns) {
    case OWN_RP: return "RP";
    case OWN_LA: return "LA";
    case OWN_TG: return "TG";
    case OWN_TC: return "TC";
    default:     return "--";
    }
}

static const char *RaceLog_ModeStr(uint8_t mode)
{
    switch (mode) {
    case MODE_START: return "START";
    case MODE_GUARD: return "GUARD";
    case MODE_WIN:   return "WIN";
    case MODE_TURN:  return "TURN";
    default:         return "----";
    }
}

/* 单行状态: 时间, 控制来源, 传感器, 循迹输出, 里程/段, 触发, 转弯, 速度环, 楔形 */
void RaceLog_Line(uint8_t mask, uint8_t owns, uint8_t mode, uint8_t flt)
{
    uint8_t i;

    Serial_SendString("t=");
    Serial_SendInt((int32_t)Tick_GetMs());
    Serial_SendString(" ctl=");
    Serial_SendString(Drive_GetSourceStr());

    Serial_SendString("S1-S8=");
    for (i = 0; i < 8U; i++) {
        Serial_SendByte((mask & (uint8_t)(1U << i)) ? '1' : '0');
    }
    Serial_SendString(" n=");
    Serial_SendInt((int32_t)LineSensor_CountActive(mask));

    Serial_SendString(" err=");
    Serial_SendInt((int32_t)LineAlign_GetError());
    Serial_SendString(" se=");
    Serial_SendInt((int32_t)LineAlign_GetClipLimitX10());
    Serial_SendString(" steer=");
    Serial_SendInt((int32_t)LineAlign_GetSteerX10());

    Serial_SendString(" yaw=");
    Serial_SendInt(Imu_GetYawX10());
    Serial_SendString(" d=");
    Serial_SendInt(Odometer_GetMm());

    Serial_SendString(" seg=");
    Serial_SendInt((int32_t)RoutePlan_GetSegIndex());
    Serial_SendString(" sd=");
    Serial_SendInt(RoutePlan_SegDoneMm());
    Serial_SendString(" sl=");
    Serial_SendInt(RoutePlan_SegLenMm());

    Serial_SendString(" mode=");
    Serial_SendString(RaceLog_ModeStr(mode));
    Serial_SendString(" owns=");
    Serial_SendString(RaceLog_OwnsStr(owns));

    Serial_SendString(" trig=");
    Serial_SendInt((int32_t)PatternTrigger_GetType());
    Serial_SendString(" hold=");
    Serial_SendInt((int32_t)PatternTrigger_GetHold());

    Serial_SendString(" turn=");
    Serial_SendInt(RoutePlan_PeekTurnX10());
    Serial_SendString(" rem=");
    Serial_SendInt(TurnCtl_GetRemainX10());

    Serial_SendString(" base=");
    Serial_SendInt((int32_t)LineAlign_GetBaseSpeed());
    Serial_SendString(" dl=");
    Serial_SendInt((int32_t)Drive_GetLeft());
    Serial_SendString(" dr=");
    Serial_SendInt((int32_t)Drive_GetRight());

    Serial_SendString(" tcst=");
    Serial_SendInt((int32_t)TurnCtl_GetState());
    Serial_SendString(" wd=");
    Serial_SendInt(TurnCtl_GetOmegaDesX10());
    Serial_SendString(" wa=");
    Serial_SendInt(TurnCtl_GetOmegaActX10());
    Serial_SendString(" fine=");
    Serial_SendInt((int32_t)TurnCtl_GetFinePass());

    Serial_SendString(" flt=");
    Serial_SendInt((int32_t)flt);

    Serial_SendString(" slt=");
    Serial_SendInt((int32_t)SpeedLoop_GetTarget(0U));
    Serial_SendByte(',');
    Serial_SendInt((int32_t)SpeedLoop_GetTarget(1U));
    Serial_SendString(" sla=");
    Serial_SendInt((int32_t)SpeedLoop_GetActual(0U));
    Serial_SendByte(',');
    Serial_SendInt((int32_t)SpeedLoop_GetActual(1U));
    Serial_SendString(" slp=");
    Serial_SendInt((int32_t)SpeedLoop_GetPwm(0U));
    Serial_SendByte(',');
    Serial_SendInt((int32_t)SpeedLoop_GetPwm(1U));
    Serial_SendString(" sflt=");
    Serial_SendInt((int32_t)SpeedLoop_GetFault());

    Serial_SendString(" wp=");
    Serial_SendInt((int32_t)LineAlign_GetWedgePhase());
    Serial_SendString(" wx=");
    Serial_SendInt((int32_t)LineAlign_GetWedgeCruiseMm());
    Serial_SendString(" wo=");
    Serial_SendInt((int32_t)LineAlign_GetWedgeOffX10());
    Serial_SendString(" wt=");
    Serial_SendInt((int32_t)LineAlign_GetWedgeTargetDX10());
    Serial_SendString(" wr=");
    Serial_SendInt((int32_t)LineAlign_GetWedgeExitReason());
    Serial_SendString(" by=");
    Serial_SendInt(LineAlign_GetWedgeBaseYawX10());
    Serial_SendString(" dy=");
    Serial_SendInt(LineAlign_GetWedgeDYawX10());
    Serial_SendString(" gy=");
    Serial_SendInt(LineAlign_GetWedgeGyroRaw());

    Serial_SendString("\r\n");
}

/* 开机配置快照: 便于从日志反推本次固件用的参数 */
void RaceLog_Config(void)
{
    Serial_SendString("\r\n[CFG] LINE_LEVEL=");
    Serial_SendInt((int32_t)LineSensor_GetActiveLevel());
    Serial_SendString(" LINE_MASK=");
    Serial_SendInt((int32_t)LINE_SENSOR_MASK);
    Serial_SendString(" LAMP_GATE=");
    Serial_SendInt((int32_t)LA_GLOBAL_LAMP_GATE);
    Serial_SendString(" GATE_MAX=");
    Serial_SendInt((int32_t)LA_GATE_LAMP_MAX);
    Serial_SendString(" CLIP2=");
    Serial_SendInt((int32_t)LA_TWO_LAMP_ERR_CLIP_EN);
    Serial_SendString(" GYRO_DAMP=");
    Serial_SendInt((int32_t)(LA_GYRO_DAMP_MAX * 10.0f));
    Serial_SendString(" GUARD=");
    Serial_SendInt((int32_t)RP_GUARD_MM);
    Serial_SendString(" OVER=");
    Serial_SendInt((int32_t)RP_WINDOW_OVER_MM);
    Serial_SendString(" PRE_ADV=");
    Serial_SendInt((int32_t)TURN_PRE_ADV_MM);
    Serial_SendString(" D45_ADV=");
    Serial_SendInt((int32_t)TURN_DIAG45_ADV_MM);
    Serial_SendString(" LOST_ADV=");
    Serial_SendInt((int32_t)TURN_LOST_ADV_MM);
    Serial_SendString(" FINE_DPS=");
    Serial_SendInt((int32_t)PT_OMEGA_FINE_DPS);
    Serial_SendString(" BRAKE_A_LEARN=");
    Serial_SendInt((int32_t)PT_BRAKE_A_LEARN_EN);
    Serial_SendString(" ROUTE_LEN=");
    Serial_SendInt((int32_t)RoutePlan_RouteLen);
    Serial_SendString("\r\n");
}

/* 字段图例(开机帮助的一部分) */
void RaceLog_Legend(void)
{
    Serial_SendString("[LEGEND] t=ms ctl=实际写电机者(PID/LAGATE/DASH/TCPRE/TCTURN/TCBRK/STOP/NONE)\r\n");
    Serial_SendString("[LEGEND] owns=仲裁授权(RP/LA/TG/TC) mode=START/GUARD/WIN/TURN trig=0无/1直角/2其他/3DIAG45/4定点\r\n");
    Serial_SendString("[LEGEND] tcst=TC状态(1加速/2减速/3爬行/4刹车) wd/wa=期望/实际角速x10 fine=补位次数\r\n");
    Serial_SendString("[LEGEND] slt/sla/slp=速度环 目标/实际/PWM (计数每10ms), sflt=1堵转锁死\r\n");
    Serial_SendString("[LEGEND] wp=楔形阶段0空/1抬/2斜/3收 wx=本次斜行mm(固定80) wo=目标偏角x10 wt=目标航向偏移x10 wr=退出原因\r\n");
    Serial_SendString("[LEGEND] by=进入基准航向x10 dy=本帧航向误差x10 gy=本帧陀螺原始x10 (只偏1灯|err|=2走楔形)\r\n");
}

void RaceLog_Start(void)
{
    Serial_SendString("\r\n[START] t=");
    Serial_SendInt((int32_t)Tick_GetMs());
    Serial_SendString(" d=");
    Serial_SendInt(Odometer_GetMm());
    Serial_SendString("\r\n");
}
