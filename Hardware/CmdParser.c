#include "CmdParser.h"
#include "Serial.h"
#include "RoutePlan.h"
#include "PatternTrigger.h"
#include "TurnCtl.h"
#include "Motor.h"
#include "Encoder.h"
#include "LineSensor.h"
#include "SpeedLoop.h"
#include "Odometer.h"

/*
 * 命令以单个字符分派(不区分大小写, 少数带参数), 详见 Cmd_Execute()。
 * 所有提示文本都是协议的一部分, 修改会使日志/上位机脚本失配。
 */

static char    s_buf[CMD_LINE_MAX];
static uint8_t s_len;
static uint8_t s_overflow;

static uint8_t s_benchActive = 0U;

/* 解析十进制整数(支持 +/-), 数值 > 1000 视为非法; 成功返回 1 并推进 *pos */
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
            return 0U;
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

/* xs: 打印 8 路原始电平 + 过滤后的掩码/亮灯数 */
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
    Serial_SendInt((int32_t)LineSensor_GetActiveLevel());
    Serial_SendString(" mask=");
    for (i = 0U; i < LINE_SENSOR_COUNT; i++) {
        Serial_SendInt((int32_t)((filtered >> i) & 0x01U));
    }
    Serial_SendString(" n=");
    Serial_SendInt((int32_t)LineSensor_CountActive(filtered));
    Serial_SendString("\r\n");
}

/* xe: 打印编码器原始计数/单拍增量/累计/毛刺统计 */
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

static void Cmd_SendU8(uint8_t v)  { Serial_SendInt((int32_t)v); }

/* 行驶中禁止切换模式/配置, 打印提示并返回 0 */
static uint8_t Cmd_CanSwitch(void)
{
    if (Main_IsRunning() != 0U) {
        Serial_SendString("\r\n[MODE] ignored: stop first (PA0)\r\n");
        return 0U;
    }
    return 1U;
}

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

/* k: 打印路线/触发/起点模式当前状态 */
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

/* ============================== 命令分派 ============================== */
static void Cmd_Execute(void)
{
    if (s_len == 0U) {
        return;
    }

    switch (s_buf[0]) {
    case 'R':
    case 'r':
        /* r1..r4 = 镜像 + 走法, 强制全程起步; 其他 r* 打印路线状态 */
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
        /* l1..l4 = 非镜像 + 走法, 强制全程起步; 其他 l* 打印帮助 */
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
        /* gq=格前起点 gh=格后起点 gt=跳格 */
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
        /* ke 预留 / kz 发车直线布防 / km 镜像; 无参数打印状态 */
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
        /* tg = 跳格(同 gt); tn<角度 x10> = 单独测试转弯(触发类型填 1) */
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
                if (TurnCtl_Request(deg, 1U ) != 0U) {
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
        /* sp 冲刺开关: 预留命令, 仅回显状态 */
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
        /* 台架/调试: xb 点动, x0 停, xe 编码器, xs 传感器, xc 里程比例, xcz 清零 */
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
                /* 首次进入台架: 先关速度环, 防止它跟用户抢电机 */
                if (s_benchActive == 0U) {
                    SpeedLoop_SetEnabled(0U);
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
                    SpeedLoop_SetEnabled(1U);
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

    case 'H':
    case 'h':
        /* 单字符 H: 黑线为有效电平(active=1) */
        if (s_len == 1U) {
            if (Cmd_CanSwitch()) {
                LineSensor_SetActiveLevel(1U);
                Serial_SendString("\r\n[LINE] black H active=1\r\n");
            }
        } else {
            Serial_SendString("\r\n[LINE] single H=black B=white\r\n");
        }
        break;

    case 'B':
    case 'b':
        /* 单字符 B: 白线为有效电平(active=0) */
        if (s_len == 1U) {
            if (Cmd_CanSwitch()) {
                LineSensor_SetActiveLevel(0U);
                Serial_SendString("\r\n[LINE] white B active=0\r\n");
            }
        } else {
            Serial_SendString("\r\n[LINE] single H=black B=white\r\n");
        }
        break;

    case 'V':
    case 'v':
        /* vf<n>: 速度环前馈缩放 0..200(%), 无参数只查询 */
        if ((s_len > 1U) && ((s_buf[1] == 'f') || (s_buf[1] == 'F'))) {
            if (s_len > 2U) {
                uint8_t p = 2U;
                int16_t v = 0;
                if (Cmd_ReadInt(&p, &v) != 0U) {
                    SpeedLoop_SetFFScale(v);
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

/* ============================== 接收与行缓冲 ============================== */
void CmdParser_Init(void)
{
    uint8_t i;
    for (i = 0U; i < CMD_LINE_MAX; i++) {
        s_buf[i] = 0;
    }
    s_len      = 0U;
    s_overflow = 0U;
}

uint8_t Cmd_BenchActive(void)
{
    return s_benchActive;
}

/* 退出台架: 停电机, 恢复速度环 */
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

/* 主循环轮询: 取出接收字节拼行, 遇到 \r 或 \n 执行整行 */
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
