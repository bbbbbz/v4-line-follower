/**
  ******************************************************************************
  * @file    CmdParser.c
  * @brief   V2 串口运行时命令解析实现
  ******************************************************************************
  */

#include "CmdParser.h"
#include "Serial.h"
#include "RoutePlan.h"
#include "PatternTrigger.h"
#include "TurnCtl.h"
#include "Motor.h"      /* 台架直控 xb/x0 */
#include "Encoder.h"    /* 台架读编码器 xe */
#include "LineSensor.h" /* 台架读传感器原始电平 xs */
#include "SpeedLoop.h"  /* 台架期间让速度环让路 */
#include "Odometer.h"   /* 台架里程标定 xc (2026-12-15 换车重标) */

/* 命令缓冲区：逐字节累积，遇到 \r 或 \n 认为一条命令结束 */
static char    s_buf[CMD_LINE_MAX];
static uint8_t s_len;
static uint8_t s_overflow;

/*
 * 台架直控状态 (仅停车态可用, 不参与比赛逻辑):
 *   1 = xb 已接管电机, main 的待机分支不要 Drive_Stop() 覆盖它,
 *       速度环已临时关闭(否则它 10ms 一拍往 0 写 PWM)。
 *   任何回到比赛路径的入口(PA0 发车 / x0)都必须调 Cmd_BenchCancel() 复位。
 */
static uint8_t s_benchActive = 0U;

/* ---------------- 内部: 台架辅助 ---------------- */

/* 解析十进制有符号整数(最多 4 位), 成功返回 1 并推进 *pos */
static uint8_t Cmd_ReadInt(uint8_t *pos, int16_t *out)
{
    uint8_t p = *pos;
    uint8_t neg = 0U;
    int16_t v = 0;
    uint8_t any = 0U;

    if ((p < s_len) && ((s_buf[p] == '-') || (s_buf[p] == '+'))) {
        neg = (s_buf[p] == '-') ? 1U : 0U;
        p++;
    }
    while ((p < s_len) && (s_buf[p] >= '0') && (s_buf[p] <= '9')) {
        v = (int16_t)(v * 10 + (int16_t)(s_buf[p] - '0'));
        if (v > 1000) {
            return 0U;      /* 合法量程只有 ±100, 超了直接判非法, 防溢出 */
        }
        p++;
        any = 1U;
    }
    if (any == 0U) {
        return 0U;
    }
    *out = (neg != 0U) ? (int16_t)(-v) : v;
    *pos = p;
    return 1U;
}

/* 传感器逐路原始电平 + 当前极性/掩码, 一次看清硬件信号与极性 */
static void Cmd_SensorDump(void)
{
    uint8_t lv[LINE_SENSOR_COUNT];
    uint8_t i;
    uint8_t filtered;

    LineSensor_DumpRawLevels(lv);
    filtered = LineSensor_ReadAll();

    Serial_SendString("\r\n[SENSOR] raw(S1..S8)=");
    for (i = 0U; i < LINE_SENSOR_COUNT; i++) {
        Serial_SendInt((int32_t)lv[i]);
    }
    Serial_SendString(" active=");
    Serial_SendInt((int32_t)LINE_ACTIVE_LEVEL);
    Serial_SendString(" mask=");
    for (i = 0U; i < LINE_SENSOR_COUNT; i++) {
        Serial_SendInt((int32_t)((filtered >> i) & 0x01U));
    }
    Serial_SendString(" n=");
    Serial_SendInt((int32_t)LineSensor_CountActive(filtered));
    Serial_SendString("\r\n");
}

static void Cmd_BenchReportEnc(void)
{
    Serial_SendString("\r\n[ENC]");
    Serial_SendString(" raw=");
    Serial_SendInt((int32_t)Encoder_ReadRawCount(0U));
    Serial_SendString("/");
    Serial_SendInt((int32_t)Encoder_ReadRawCount(1U));
    Serial_SendString(" delta=");
    Serial_SendInt((int32_t)Encoder_GetDelta(0U));
    Serial_SendString("/");
    Serial_SendInt((int32_t)Encoder_GetDelta(1U));
    Serial_SendString(" total=");
    Serial_SendInt(Encoder_GetTotal(0U));
    Serial_SendString("/");
    Serial_SendInt(Encoder_GetTotal(1U));
    Serial_SendString(" glitch=");
    Serial_SendInt((int32_t)Encoder_GetGlitchCount());
    Serial_SendString(" healthy=");
    Serial_SendInt((int32_t)Encoder_IsHealthy());
    Serial_SendString(" inv=");
    Serial_SendInt((int32_t)ENC_LEFT_INVERT);
    Serial_SendString("/");
    Serial_SendInt((int32_t)ENC_RIGHT_INVERT);
    Serial_SendString("\r\n");
}

/* ---------------- 内部: 打印辅助 ---------------- */

static void Cmd_SendU8(uint8_t v)  { Serial_SendInt((int32_t)v); }

/* V4: 跑动中拒绝切换配置 (停车态才生效) */
static uint8_t Cmd_CanSwitch(void)
{
    if (Main_IsRunning() != 0U) {
        Serial_SendString("\r\n[MODE] ignored: stop first (PA0)\r\n");
        return 0U;
    }
    return 1U;
}

/* 起点模式名, 供回显 */
static const char *Cmd_StartName(uint8_t s)
{
    switch (s) {
    case RP_START_SKIP: return "SKIP(tg)";
    case RP_START_GQ:   return "GQ(gq)";
    case RP_START_GH:   return "GH(gh)";
    case RP_START_FULL:
    default:            return "FULL";
    }
}

static void Cmd_ReportRoute(void)
{
    Serial_SendString("\r\n[RP] active=");
    Cmd_SendU8(RoutePlan_Active());
    Serial_SendString(" seg=");
    Cmd_SendU8(RoutePlan_GetSegIndex());
    Serial_SendString("/");
    Serial_SendInt((int32_t)RoutePlan_RouteLen);
    Serial_SendString(" sd=");
    Serial_SendInt(RoutePlan_SegDoneMm());
    Serial_SendString(" sl=");
    Serial_SendInt(RoutePlan_SegLenMm());
    Serial_SendString(" turn=");
    Serial_SendInt(RoutePlan_PeekTurnX10());
    Serial_SendString(" guard=");
    Cmd_SendU8(RoutePlan_InGuard());
    Serial_SendString(" mir=");
    Cmd_SendU8(RoutePlan_GetMirror());
    Serial_SendString(" way=");
    Cmd_SendU8(RoutePlan_GetWay());
    Serial_SendString(" start=");
    Serial_SendString(Cmd_StartName(RoutePlan_GetStart()));
    Serial_SendString(" dash=");
    Cmd_SendU8(PatternTrigger_GetDashPhase());
    Serial_SendString("\r\n");
}

static void Cmd_Execute(void)
{
    if (s_len == 0U) {
        return;
    }

    switch (s_buf[0]) {
    case 'R':
    case 'r':
        /* V4: r1..r4 = 镜像开 + 走法1..4 + 强制全程; 单字符 r 保留原报告 */
        if ((s_len == 2U) && (s_buf[1] >= '1') && (s_buf[1] <= '4')) {
            if (Cmd_CanSwitch()) {
                uint8_t w = (uint8_t)(s_buf[1] - '0');
                RoutePlan_SetConfig(1U, w, RP_START_FULL);
                Serial_SendString("\r\n[MODE] mirror ON way=");
                Cmd_SendU8(w);
                Serial_SendString(" start=FULL -> next start\r\n");
            }
        } else {
            Cmd_ReportRoute();
        }
        break;

    case 'L':
    case 'l':
        /* V4: l1..l4 = 镜像关 + 走法1..4 + 强制全程; 单字符 l 给帮助 */
        if ((s_len == 2U) && (s_buf[1] >= '1') && (s_buf[1] <= '4')) {
            if (Cmd_CanSwitch()) {
                uint8_t w = (uint8_t)(s_buf[1] - '0');
                RoutePlan_SetConfig(0U, w, RP_START_FULL);
                Serial_SendString("\r\n[MODE] mirror OFF way=");
                Cmd_SendU8(w);
                Serial_SendString(" start=FULL -> next start\r\n");
            }
        } else {
            Serial_SendString("\r\n[MODE] l1..l4=非镜像走法 r1..r4=镜像走法 (数字=①468/②248/③138/④349)\r\n");
        }
        break;

    case 'G':
    case 'g':
        /* V4: tg=跳格 / gq=格前起点 / gh=格后起点, 只改起点维度, 不碰镜像和走法 */
        if (s_len == 2U) {
            uint8_t st = 0xFFU;
            if (s_buf[1] == 't') { st = RP_START_SKIP; }
            else if (s_buf[1] == 'q') { st = RP_START_GQ; }
            else if (s_buf[1] == 'h') { st = RP_START_GH; }
            if (st != 0xFFU) {
                if (Cmd_CanSwitch()) {
                    RoutePlan_SetStart(st);
                    Serial_SendString("\r\n[MODE] start=");
                    Serial_SendString(Cmd_StartName(st));
                    Serial_SendString(" -> next start\r\n");
                }
            } else {
                Serial_SendString("\r\n[MODE] tg/jump gq/格前 gh/格后\r\n");
            }
        } else {
            Serial_SendString("\r\n[MODE] tg=跳格 gq=格前 gh=格后\r\n");
        }
        break;

    case 'K':
    case 'k':
        /*
         * V2 命令：
         *   k           打印 [RP] 状态
         *   ke1/ke0     使能/关闭（预留）
         *   kz1/kz0     起点撞线预置开/关
         *   km1/km0     镜像赛道开/关
         */
        {
            char c = (s_len > 1U) ? s_buf[1] : '\0';

            if ((c == 'e') || (c == 'E')) {
                if ((s_len > 2U) && (s_buf[2] == '1')) {
                    Serial_SendString("\r\n[RP] enable (reserved)\r\n");
                } else if ((s_len > 2U) && (s_buf[2] == '0')) {
                    Serial_SendString("\r\n[RP] disable (reserved)\r\n");
                } else {
                    Cmd_ReportRoute();
                }
            } else if ((c == 'z') || (c == 'Z')) {
                if ((s_len > 2U) && (s_buf[2] == '1')) {
                    PatternTrigger_SetArmed(1U);
                    Serial_SendString("\r\n[RP] dash ARMED (next PA0)\r\n");
                } else if ((s_len > 2U) && (s_buf[2] == '0')) {
                    PatternTrigger_SetArmed(0U);
                    Serial_SendString("\r\n[RP] dash OFF\r\n");
                } else {
                    Cmd_ReportRoute();
                }
            } else if ((c == 'm') || (c == 'M')) {
                if ((s_len > 2U) && (s_buf[2] == '1')) {
                    RoutePlan_SetMirror(1U);
                    Serial_SendString("\r\n[RP] mirror ON\r\n");
                } else if ((s_len > 2U) && (s_buf[2] == '0')) {
                    RoutePlan_SetMirror(0U);
                    Serial_SendString("\r\n[RP] mirror OFF\r\n");
                } else {
                    Cmd_ReportRoute();
                }
            } else {
                Cmd_ReportRoute();
                Serial_SendString("[RP] k ke1/ke0 kz1/kz0 km1/km0\r\n");
            }
        }
        break;

    case 'T':
    case 't':
        /*
         * tn<角度> 单独测试转弯（如 tn900 = 右转 90°，tn-900 = 左转 90°）。
         * V4: tg = 跳格起点(t字母被转弯占用, 在此分流)。
         */
        if ((s_len == 2U) && ((s_buf[1] == 'g') || (s_buf[1] == 'G'))) {
            if (Cmd_CanSwitch()) {
                RoutePlan_SetStart(RP_START_SKIP);
                Serial_SendString("\r\n[MODE] start=SKIP(tg) -> next start\r\n");
            }
            break;
        }
        {
            if ((s_len > 1U) && (s_buf[1] == 'n')) {
                int32_t deg = 0;
                uint8_t neg = 0U;
                uint8_t p = 2U;
                uint8_t any = 0U;
                if ((s_len > 2U) && (s_buf[2] == '-')) {
                    neg = 1U;
                    p = 3U;
                }
                while ((p < s_len) && (s_buf[p] >= '0') && (s_buf[p] <= '9')) {
                    deg = deg * 10 + (int32_t)(s_buf[p] - '0');
                    p++;
                    any = 1U;
                }
                if (!any || deg == 0 || deg > 3600) {
                    Serial_SendString("\r\n[TC] tn<角度0.1°> e.g. tn900 = 右转90°, tn-900 = 左转90°\r\n");
                    break;
                }
                if (neg) { deg = -deg; }
                if (TurnCtl_Request(deg, 1U /* RIGHT90 */) != 0U) {
                    Serial_SendString("\r\n[TC] start turn=");
                    Serial_SendInt(deg);
                    Serial_SendString("\r\n");
                } else {
                    Serial_SendString("\r\n[TC] start FAILED (IMU offline or busy)\r\n");
                }
            } else {
                Serial_SendString("\r\n[TC] tn<角度> 单独测试转弯\r\n");
            }
        }
        break;

    case 'S':
    case 's':
        /*
         * sp1/sp0 加减速开关（预留，默认关）。
         */
        {
            if ((s_len > 1U) && (s_buf[1] == 'p')) {
                if ((s_len > 2U) && (s_buf[2] == '1')) {
                    Serial_SendString("\r\n[SP] sprint ON (reserved)\r\n");
                } else if ((s_len > 2U) && (s_buf[2] == '0')) {
                    Serial_SendString("\r\n[SP] sprint OFF\r\n");
                } else {
                    Serial_SendString("\r\n[SP] sprint OFF (default)\r\n");
                }
            } else {
                Serial_SendString("\r\n[SP] sp1/sp0 加减速开关\r\n");
            }
        }
        break;

    case 'X':
    case 'x':
        /*
         * TB6612 台架命令 (仅停车态, 不进比赛逻辑; 上赛道前可整段删掉):
         *   xb<L>,<R>  直给左右轮百分比(-100..100), 例: xb30,30 / xb-20,20
         *   x0         台架停车并退出直控(恢复速度环默认状态)
         *   xe         打印两路编码器原始计数/增量/累计/毛刺/方向宏
         *   xs         打印 S1..S8 逐路原始 OUT(PA5) 电平 + 极性 + 掩码(定位传感器)
         *   xc         查询里程系数/累计里程/计数 (换车重标定 2026-12-15)
         *   xc<scale>  写入里程系数(千分比,100..5000,停车态), 例 xc1152
         *   xcz        里程清零(停车态)
         * 里程标定流程: xcz -> 手推/直行 2m -> xc 读 mm -> 新scale=旧scale*2000/读数 -> xc新值 -> xcz 再验证
         * 用途: ①验轮向与转向 ②手推车轮定 ENC_x_INVERT ③量死区
         *       ④匀速跑 2m 量 SL_COUNTS_AT_100 与 Odometer 比例。
         */
        {
            char c = (s_len > 1U) ? s_buf[1] : '\0';

            if ((c == 'b') || (c == 'B')) {
                uint8_t pos = 2U;
                int16_t l = 0;
                int16_t r = 0;
                uint8_t ok = 0U;

                if (Cmd_CanSwitch() == 0U) {
                    break;
                }
                if (Cmd_ReadInt(&pos, &l) != 0U) {
                    if ((pos < s_len) && (s_buf[pos] == ',')) {
                        pos++;
                        if ((Cmd_ReadInt(&pos, &r) != 0U) && (pos == s_len) &&
                            (l >= -100) && (l <= 100) &&
                            (r >= -100) && (r <= 100)) {
                            ok = 1U;
                        }
                    }
                }
                if (ok == 0U) {
                    Serial_SendString("\r\n[BENCH] xb<L>,<R> L,R=-100..100 e.g. xb30,30 ; x0 stop ; xe enc ; xs sensor\r\n");
                    break;
                }
                if (s_benchActive == 0U) {
                    SpeedLoop_SetEnabled(0U);   /* 让速度环让路, 否则它 10ms 写回 0 */
                }
                s_benchActive = 1U;
                Motor_Drive(l, r);
                Serial_SendString("\r\n[BENCH] drive L=");
                Serial_SendInt((int32_t)l);
                Serial_SendString(" R=");
                Serial_SendInt((int32_t)r);
                Serial_SendString(" (x0 stop)\r\n");
            } else if (c == '0') {
                if (s_benchActive != 0U) {
                    s_benchActive = 0U;
                    Motor_StopAll();
#if (SL_ENABLE_DEFAULT != 0)
                    SpeedLoop_SetEnabled(1U);   /* 恢复上电默认: 速度环使能 */
#endif
                } else {
                    Motor_StopAll();
                }
                Serial_SendString("\r\n[BENCH] stop\r\n");
            } else if ((c == 'e') || (c == 'E')) {
                Cmd_BenchReportEnc();
            } else if ((c == 's') || (c == 'S')) {
                Cmd_SensorDump();
            } else if ((c == 'c') || (c == 'C')) {
                /* 里程系数标定: xc 查询 / xc<scale> 写入(停车态) / xcz 清零(停车态) */
                if ((s_len > 2U) && ((s_buf[2] == 'z') || (s_buf[2] == 'Z'))) {
                    if (Cmd_CanSwitch() != 0U) {
                        Odometer_Reset();
                        Serial_SendString("\r\n[ODO] reset mm=0\r\n");
                    }
                } else if (s_len > 2U) {
                    uint8_t pos = 2U;
                    int16_t sv = 0;
                    if ((Cmd_ReadInt(&pos, &sv) != 0U) && (pos == s_len) &&
                        (sv >= 100) && (sv <= 5000)) {
                        if (Cmd_CanSwitch() != 0U) {
                            Odometer_SetScale((int32_t)sv);
                            Serial_SendString("\r\n[ODO] scale=");
                            Serial_SendInt(Odometer_GetScale());
                            Serial_SendString("\r\n");
                        }
                    } else {
                        Serial_SendString("\r\n[ODO] xc<scale> 100..5000 e.g. xc1152 ; xcz reset\r\n");
                    }
                } else {
                    Serial_SendString("\r\n[ODO] scale=");
                    Serial_SendInt(Odometer_GetScale());
                    Serial_SendString(" mm=");
                    Serial_SendInt(Odometer_GetMm());
                    Serial_SendString(" cnt=");
                    Serial_SendInt(Odometer_GetCounts());
                    Serial_SendString("\r\n");
                }
            } else {
                Serial_SendString("\r\n[BENCH] xb<L>,<R> x0 xe xs xc<scale> xcz\r\n");
            }
        }
        break;

    case 'V':
    case 'v':
        /* vf<0..200> 前馈强度倍率(%): 0=关, 100=原值。无参数则回显当前值。
         * 只改运行时倍率, 不进任何 reset 路径, 发车后保持; 掉电恢复 0。 */
        if ((s_len > 1U) && ((s_buf[1] == 'f') || (s_buf[1] == 'F'))) {
            if (s_len > 2U) {
                uint8_t p = 2U;
                int16_t v = 0;
                if (Cmd_ReadInt(&p, &v) != 0U) {
                    SpeedLoop_SetFFScale(v);   /* setter 内已夹到 0~200 */
                }
            }
            Serial_SendString("\r\n[FF] scale=");
            Serial_SendInt((int32_t)SpeedLoop_GetFFScale());
            Serial_SendString("%\r\n");
        } else {
            Serial_SendString("\r\n[FF] vf<0..200> 前馈强度倍率 (0=关 100=原值)\r\n");
        }
        break;

    default:
        Serial_SendString("\r\n[CMD] unknown: ");
        Serial_SendString(s_buf);
        Serial_SendString("\r\n");
        break;
    }
}

/* ---------------- 公共接口 ---------------- */

void CmdParser_Init(void)
{
    uint8_t i;
    for (i = 0U; i < CMD_LINE_MAX; i++) {
        s_buf[i] = 0;
    }
    s_len      = 0U;
    s_overflow = 0U;
}

/* 台架直控是否正在接管电机(main 的待机分支据此跳过 Drive_Stop) */
uint8_t Cmd_BenchActive(void)
{
    return s_benchActive;
}

/*
 * 退出台架直控并停车, 恢复速度环上电默认状态。
 * 必须在所有"回到比赛路径"的入口调用(当前: StartFollowing 开头)。
 * 没进过台架时是空操作, 不会扰动速度环。
 */
void Cmd_BenchCancel(void)
{
    if (s_benchActive == 0U) {
        return;
    }
    s_benchActive = 0U;
    Motor_StopAll();
#if (SL_ENABLE_DEFAULT != 0)
    SpeedLoop_SetEnabled(1U);
#endif
}

void CmdParser_Update(void)
{
    uint8_t ch;

    while (Serial_GetRxData(&ch) != 0U) {
        if ((ch == '\r') || (ch == '\n')) {
            if (s_overflow == 0U) {
                s_buf[s_len] = 0;
                Cmd_Execute();
            } else {
                Serial_SendString("\r\n[CMD] too long\r\n");
            }
            s_len      = 0U;
            s_overflow = 0U;
        } else if (s_len < (CMD_LINE_MAX - 1U)) {
            s_buf[s_len] = (char)ch;
            s_len++;
        } else {
            s_overflow = 1U;
        }
    }
}
