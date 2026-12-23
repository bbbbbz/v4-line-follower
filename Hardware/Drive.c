/*
 * =====================================================================
 * Drive.c —— 差速混控 + 唯一上层电机出口
 * ---------------------------------------------------------------------
 * 所属层次 : 执行
 * 调用节拍 : 5ms (各控制模块调用)
 * 输入     : 左右轮速度 (-100..100) / 弧线(基速, 转向)
 * 输出     : SpeedLoop 目标 (速度环开启时) 或 Motor_SetAll
 * 关键参数 : 2WD 仅 LEFT_REAR / RIGHT_REAR 有效; 速度 -100..100
 * 硬件依赖 : Motor
 * =====================================================================
 */

#include "Drive.h"
#include "SpeedLoop.h"

static int16_t s_left  = 0;
static int16_t s_right = 0;
static uint8_t s_mode  = DRV_MODE_STOP;

static uint8_t s_src = DRV_SRC_NONE;

static const uint8_t s_chanMap[2] = { (uint8_t)DRV_CH_LEFT,
                                      (uint8_t)DRV_CH_RIGHT };

static int16_t Drive_Clamp(int32_t v)
{
    if (v > (int32_t)DRV_SPEED_MAX) {
        return (int16_t)DRV_SPEED_MAX;
    }
    if (v < (int32_t)DRV_SPEED_MIN) {
        return (int16_t)DRV_SPEED_MIN;
    }
    return (int16_t)v;
}

/* 把左右轮速度写进四通道数组, 未用通道填 0 */
static void Drive_WriteChannels(int16_t left, int16_t right)
{
    int16_t req[4];

    req[MOTOR_LEFT_FRONT]  = 0;
    req[MOTOR_LEFT_REAR]   = 0;
    req[MOTOR_RIGHT_FRONT] = 0;
    req[MOTOR_RIGHT_REAR]  = 0;

    req[s_chanMap[0]] = left;
    req[s_chanMap[1]] = right;

    Motor_SetAll(req[MOTOR_LEFT_FRONT], req[MOTOR_LEFT_REAR],
                 req[MOTOR_RIGHT_FRONT], req[MOTOR_RIGHT_REAR]);
}

void Drive_Init(void)
{
    Motor_ExcludeDirPins(0U);

    Motor_Init();
    Drive_Stop();
}

/*
 * 设左右轮百分比速度。
 * 若速度环已使能, 只更新 SpeedLoop 目标并记下请求值, 实际 PWM 由速度环出;
 * 否则直接写 Motor。
 */
void Drive_SetWheel(int16_t left, int16_t right)
{
    int16_t reqL = left;
    int16_t reqR = right;

    if (SpeedLoop_OwnsMotor() != 0U) {
        return;
    }
    if (SpeedLoop_IsEnabled() != 0U) {
        SpeedLoop_SetTargetFromPercent(left, right);
        s_left  = left;
        s_right = right;
        s_mode  = ((left == 0) && (right == 0)) ? DRV_MODE_STOP : DRV_MODE_WHEEL;
        return;
    }

    {
        int16_t l = Drive_Clamp((int32_t)reqL);
        int16_t r = Drive_Clamp((int32_t)reqR);

        s_left  = l;
        s_right = r;

        s_mode = ((l == 0) && (r == 0)) ? DRV_MODE_STOP : DRV_MODE_WHEEL;

        Drive_WriteChannels(l, r);
    }
}

void Drive_Arc(float base, float steer)
{
    float l = base + steer;
    float r = base - steer;

    if (l > (float)DRV_SPEED_MAX) {
        l = (float)DRV_SPEED_MAX;
    } else if (l < (float)DRV_SPEED_MIN) {
        l = (float)DRV_SPEED_MIN;
    }

    if (r > (float)DRV_SPEED_MAX) {
        r = (float)DRV_SPEED_MAX;
    } else if (r < (float)DRV_SPEED_MIN) {
        r = (float)DRV_SPEED_MIN;
    }

    Drive_SetWheel((int16_t)l, (int16_t)r);
}

void Drive_Pivot(int8_t dir, int16_t magnitude)
{
    int32_t m = (int32_t)magnitude;

    if (dir == 0) {
        Drive_Stop();
        return;
    }

    if (m < 0) {
        m = -m;
    }
    if (m > (int32_t)DRV_SPEED_MAX) {
        m = (int32_t)DRV_SPEED_MAX;
    }

    if (m == 0) {
        Drive_Stop();
        return;
    }

    if (dir > 0) {
        Drive_SetWheel((int16_t)m, (int16_t)(-m));
    } else {
        Drive_SetWheel((int16_t)(-m), (int16_t)m);
    }

    s_mode = DRV_MODE_PIVOT;
}

void Drive_Stop(void)
{
    SpeedLoop_Hold();

    s_left  = 0;
    s_right = 0;
    s_mode  = DRV_MODE_STOP;

    if (s_src == DRV_SRC_NONE) {
        s_src = DRV_SRC_STOP;
    }

    Motor_StopAll();
}

void Drive_Brake(void)
{
    s_left  = 0;
    s_right = 0;
    s_mode  = DRV_MODE_BRAKE;

    Motor_BrakeAll();
}

int16_t Drive_GetLeft(void)
{
    return s_left;
}

int16_t Drive_GetRight(void)
{
    return s_right;
}

uint8_t Drive_GetMode(void)
{
    return s_mode;
}

void Drive_BeginTick(void)
{
    s_src = DRV_SRC_NONE;
}

void Drive_NoteSource(uint8_t src)
{
    s_src = src;
}

uint8_t Drive_GetSource(void)
{
    return s_src;
}

const char *Drive_GetSourceStr(void)
{
    switch (s_src) {
    case DRV_SRC_STOP:     return "STOP";
    case DRV_SRC_PID:      return "PID";
    case DRV_SRC_LAGATE:   return "LAGATE";
    case DRV_SRC_DASH:     return "DASH";
    case DRV_SRC_TCPREADV: return "TCPRE";
    case DRV_SRC_TCTURN:   return "TCTURN";
    case DRV_SRC_TCBRAKE:  return "TCBRK";
    case DRV_SRC_SL:       return "SL";
    default:               return "NONE";
    }
}
