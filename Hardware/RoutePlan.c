#include "RoutePlan.h"
#include "Odometer.h"

/* ============================== 路线表 ==============================
 * 每行: { lenMm, turnX10, guardMm, advAddMm, hiMm, attr }
 * 表头[0..2] + 九宫格入口(RP_D*) + 九宫格段(RP_E*) + 表尾(...)。
 * 修改任何数值前先确认对应测试记录与 Docs/路线预进对照表。
 */

/* 表头: 段0 出盒 45°, 段1 切角第二段, 段2~4 进场长直/弯 */
#define RP_ROUTE_HEAD                                                        \
    {  500,  450, RP_DIAG45_GUARD_MM, 0, RP_DIAG45_HI_MM,                    \
       SEG_ATTR_DIAG45 | SEG_ATTR_POINT_FB | SEG_ATTR_HI_FIXED },            \
    {  116,  450, 0, -16.5f, RP_DIAG45B_HI_MM,                               \
       SEG_ATTR_MID3 | SEG_ATTR_POINT_FB | SEG_ATTR_HI_FIXED },              \
    { 2280, -1200, RP_GUARD_MM, -13, 0, SEG_ATTR_WAIT_LOST },                \
    {  500, -1200, RP_GUARD_MM, -13, 0, SEG_ATTR_WAIT_LOST },                \
    {  800, -1200, RP_GUARD_MM,   2, 0, SEG_ATTR_WAIT_LOST },

/* 表尾: 出格后三段直角/环岛/M型/倒二直线/冲刺 */
#define RP_ROUTE_TAIL                                                        \
    {  300,   900, RP_GUARD_MM,   0, 0, SEG_ATTR_OPEN_AFTER },               \
    {  800,  -900, RP_G23_GUARD_MM, 0, RP_G23_HI_MM,                         \
       SEG_ATTR_RUN3_R90 | SEG_ATTR_MASK_LEFT | SEG_ATTR_SKIP_LAND | SEG_ATTR_HI_FIXED }, \
    {  900,  -900, RP_GUARD_MM,   0, 0, SEG_ATTR_RUN3_R90 | SEG_ATTR_MASK_RIGHT }, \
    { 1400,   900, RP_GUARD_MM,   0, 0, SEG_ATTR_RUN3_R90 | SEG_ATTR_MASK_RIGHT }, \
    { 1260,   625, RP_G26_GUARD_MM, -10, 0, SEG_ATTR_RUN3_DIAG4 },           \
    {  500,   745, RP_GUARD_MM,     0, 0, SEG_ATTR_RUN3_DIAG },              \
    {  500, -1080, RP_GUARD_MM, RP_EXTRA_ADV_MM, 0,                          \
       SEG_ATTR_RUN3_DIAG | SEG_ATTR_EXTRA_ADV },                            \
    {  500,   820, RP_GUARD_MM, RP_G28_ADV_ADD_MM, 0,                        \
       SEG_ATTR_RUN3_DIAG | SEG_ATTR_EXTRA_ADV },                            \
    {  500,  -180, RP_G30_GUARD_MM, 0, 0, SEG_ATTR_RUN3_DIAG },              \
    {  150,   900, 0,              -5, 0, SEG_ATTR_NONE },                   \
    { 8000,     0, RP_GUARD_MM,     0, 0, SEG_ATTR_SPRINT }

/* 九宫格入口段(四种走法各不相同) */
#define RP_D1  { 1500,   450, RP_GUARD_MM, 0, 0, SEG_ATTR_OPEN_G9 },
#define RP_D2  { 1500,  -450, RP_GUARD_MM, 0, 0, SEG_ATTR_OPEN_G9 },
#define RP_D3  { 1500,  -450, RP_GUARD_MM, 0, 0, SEG_ATTR_OPEN_G9 },
#define RP_D4  { 1500,   450, RP_GUARD_MM, 0, 0, SEG_ATTR_OPEN_G9 },

/* 跳格版: 入口与出格合并成一段 1800mm 直行后右 90° */
#define RP_DSKIP { 1800,  900, RP_GUARD_MM, 0, 0, SEG_ATTR_SKIP_JUMP },

/* 九宫格四套走法(段转角为无镜像基准值, 每格 400mm, 共边 800mm) */
#define RP_E1                                                                \
    {  800,  -900, 0, 0, 0, SEG_ATTR_G9 | SEG_ATTR_G9_LONG },                \
    {  400,  -900, 0, 0, 0, SEG_ATTR_G9 },                                   \
    {  400,  -900, 0, 0, 0, SEG_ATTR_G9 },                                   \
    {  400,  -900, 0, 0, 0, SEG_ATTR_G9 },                                   \
    {  400,  -900, 0, 0, 0, SEG_ATTR_G9 },                                   \
    {  800,   900, 0, 0, 0, SEG_ATTR_G9 | SEG_ATTR_G9_LONG },                \
    {  400,   900, 0, 0, 0, SEG_ATTR_G9 },                                   \
    {  400,   900, 0, 0, 0, SEG_ATTR_G9 },                                   \
    {  400,   900, 0, 0, 0, SEG_ATTR_G9 },                                   \
    {  800,  -900, 0, 0, 0, SEG_ATTR_G9 | SEG_ATTR_G9_LONG },                \
    {  400,  -900, 0, 0, 0, SEG_ATTR_G9 },                                   \
    {  400,  -900, 0, 0, 0, SEG_ATTR_G9 },                                   \
    {  400,  -900, 0, 0, 0, SEG_ATTR_G9 },                                   \
    {  400,   900, 0, 0, 0, SEG_ATTR_G9 },                                   \
    {  400,  -450, 0, 0, 0, SEG_ATTR_G9 | SEG_ATTR_G9_EXIT },

#define RP_E2                                                                \
    {  400,   900, 0, 0, 0, SEG_ATTR_G9 },                                   \
    {  400,  -900, 0, 0, 0, SEG_ATTR_G9 },                                   \
    {  400,  -900, 0, 0, 0, SEG_ATTR_G9 },                                   \
    {  400,  -900, 0, 0, 0, SEG_ATTR_G9 },                                   \
    {  400,  -900, 0, 0, 0, SEG_ATTR_G9 },                                   \
    {  800,   900, 0, 0, 0, SEG_ATTR_G9 | SEG_ATTR_G9_LONG },                \
    {  400,   900, 0, 0, 0, SEG_ATTR_G9 },                                   \
    {  400,   900, 0, 0, 0, SEG_ATTR_G9 },                                   \
    {  400,   900, 0, 0, 0, SEG_ATTR_G9 },                                   \
    {  400,  -900, 0, 0, 0, SEG_ATTR_G9 },                                   \
    {  400,   900, 0, 0, 0, SEG_ATTR_G9 },                                   \
    {  400,   900, 0, 0, 0, SEG_ATTR_G9 },                                   \
    {  400,   900, 0, 0, 0, SEG_ATTR_G9 },                                   \
    {  400,   900, 0, 0, 0, SEG_ATTR_G9 },                                   \
    {  800,   900, 0, 0, 0, SEG_ATTR_G9 | SEG_ATTR_G9_LONG },                \
    {  400,  -450, 0, 0, 0, SEG_ATTR_G9 | SEG_ATTR_G9_EXIT },

#define RP_E3                                                                \
    {  400,   900, 0, 0, 0, SEG_ATTR_G9 },                                   \
    {  400,   900, 0, 0, 0, SEG_ATTR_G9 },                                   \
    {  400,   900, 0, 0, 0, SEG_ATTR_G9 },                                   \
    {  400,   900, 0, 0, 0, SEG_ATTR_G9 },                                   \
    {  800,   900, 0, 0, 0, SEG_ATTR_G9 | SEG_ATTR_G9_LONG },                \
    {  400,  -900, 0, 0, 0, SEG_ATTR_G9 },                                   \
    {  400,  -900, 0, 0, 0, SEG_ATTR_G9 },                                   \
    {  400,  -900, 0, 0, 0, SEG_ATTR_G9 },                                   \
    {  400,  -900, 0, 0, 0, SEG_ATTR_G9 },                                   \
    {  800,   900, 0, 0, 0, SEG_ATTR_G9 | SEG_ATTR_G9_LONG },                \
    {  400,  -900, 0, 0, 0, SEG_ATTR_G9 },                                   \
    {  400,  -900, 0, 0, 0, SEG_ATTR_G9 },                                   \
    {  400,  -900, 0, 0, 0, SEG_ATTR_G9 },                                   \
    {  400,   900, 0, 0, 0, SEG_ATTR_G9 },                                   \
    {  400,   900, 0, 0, 0, SEG_ATTR_G9 },                                   \
    {  400,  -450, 0, 0, 0, SEG_ATTR_G9 | SEG_ATTR_G9_EXIT },

#define RP_E4                                                                \
    {  400,  -900, 0, 0, 0, SEG_ATTR_G9 },                                   \
    {  400,   900, 0, 0, 0, SEG_ATTR_G9 },                                   \
    {  400,   900, 0, 0, 0, SEG_ATTR_G9 },                                   \
    {  400,   900, 0, 0, 0, SEG_ATTR_G9 },                                   \
    {  400,   900, 0, 0, 0, SEG_ATTR_G9 },                                   \
    {  800,  -900, 0, 0, 0, SEG_ATTR_G9 | SEG_ATTR_G9_LONG },                \
    {  400,   900, 0, 0, 0, SEG_ATTR_G9 },                                   \
    {  400,   900, 0, 0, 0, SEG_ATTR_G9 },                                   \
    {  400,   900, 0, 0, 0, SEG_ATTR_G9 },                                   \
    {  400,  -900, 0, 0, 0, SEG_ATTR_G9 },                                   \
    {  800,  -900, 0, 0, 0, SEG_ATTR_G9 | SEG_ATTR_G9_LONG },                \
    {  400,  -900, 0, 0, 0, SEG_ATTR_G9 },                                   \
    {  400,  -900, 0, 0, 0, SEG_ATTR_G9 },                                   \
    {  400,  -900, 0, 0, 0, SEG_ATTR_G9 },                                   \
    {  400,  -900, 0, 0, 0, SEG_ATTR_G9 },                                   \
    {  400,   450, 0, 0, 0, SEG_ATTR_G9 | SEG_ATTR_G9_EXIT },

/* 四套完整路线 + 跳格路线 */
const RouteSeg_t RouteWay1[]  = { RP_ROUTE_HEAD RP_D1  RP_E1 RP_ROUTE_TAIL };
const RouteSeg_t RouteWay2[]  = { RP_ROUTE_HEAD RP_D2  RP_E2 RP_ROUTE_TAIL };
const RouteSeg_t RouteWay3[]  = { RP_ROUTE_HEAD RP_D3  RP_E3 RP_ROUTE_TAIL };
const RouteSeg_t RouteWay4[]  = { RP_ROUTE_HEAD RP_D4  RP_E4 RP_ROUTE_TAIL };
const RouteSeg_t RouteSkip[]  = { RP_ROUTE_HEAD RP_DSKIP RP_E4 RP_ROUTE_TAIL };

const uint8_t RouteLen1    = (uint8_t)(sizeof(RouteWay1) / sizeof(RouteWay1[0]));
const uint8_t RouteLen2    = (uint8_t)(sizeof(RouteWay2) / sizeof(RouteWay2[0]));
const uint8_t RouteLen3    = (uint8_t)(sizeof(RouteWay3) / sizeof(RouteWay3[0]));
const uint8_t RouteLen4    = (uint8_t)(sizeof(RouteWay4) / sizeof(RouteWay4[0]));
const uint8_t RouteLenSkip = (uint8_t)(sizeof(RouteSkip) / sizeof(RouteSkip[0]));

const RouteSeg_t *RoutePlan_Route    = RouteWay1;
uint8_t           RoutePlan_RouteLen = RouteLen1;

/* ============================== 内部状态 ============================== */
/* 配置层: 命令写入, Init 不清 */
static uint8_t s_cfgMirror = (uint8_t)RP_MIRROR_DEFAULT;
static uint8_t s_cfgWay    = (uint8_t)RP_G9_VARIANT;
static uint8_t s_cfgStart  = RP_START_FULL;

/* 运行层 */
static uint8_t  s_active    = 0U;
static uint8_t  s_idx       = 0U;
static int32_t  s_segStartMm = 0;
static uint8_t  s_mirror    = 0U;
static uint8_t  s_dashArmed = 1U;

/* ============================== 内部工具 ============================== */
/* 在表里找第一个带指定位的段, 找不到返回 0xFF */
static uint8_t RoutePlan_FindAttr(uint32_t bits)
{
    uint8_t i;
    for (i = 0U; i < RoutePlan_RouteLen; i++) {
        if ((RoutePlan_Route[i].attr & bits) != 0U) {
            return i;
        }
    }
    return 0xFFU;
}

/* ============================== 属性查询 ============================== */
uint32_t RoutePlan_CurAttr(void)
{
    uint32_t a;
    if (!s_active || s_idx >= RoutePlan_RouteLen) {
        return SEG_ATTR_NONE;
    }
    a = RoutePlan_Route[s_idx].attr;

    /* OPEN_* 位只在对应起点模式下生效 */
    if (s_cfgStart != RP_START_GQ) {
        a &= ~((uint32_t)SEG_ATTR_OPEN_G9);
    }
    if (s_cfgStart != RP_START_GH) {
        a &= ~((uint32_t)SEG_ATTR_OPEN_AFTER);
    }
    return a;
}

uint8_t RoutePlan_HasAttr(uint32_t bits)
{
    return ((RoutePlan_CurAttr() & bits) != 0U) ? 1U : 0U;
}

float RoutePlan_CurAdvAddMm(void)
{
    if (!s_active || s_idx >= RoutePlan_RouteLen) {
        return 0.0f;
    }
    return RoutePlan_Route[s_idx].advAddMm;
}

/* ============================== 生命周期 ============================== */
void RoutePlan_Init(void)
{
    s_active     = 0U;
    s_idx        = 0U;
    s_segStartMm = 0;

    s_mirror = s_cfgMirror;

    if (s_cfgStart == RP_START_SKIP) {
        RoutePlan_Route     = RouteSkip;
        RoutePlan_RouteLen  = RouteLenSkip;
    } else {
        switch (s_cfgWay) {
        case 1U: RoutePlan_Route = RouteWay1; RoutePlan_RouteLen = RouteLen1; break;
        case 2U: RoutePlan_Route = RouteWay2; RoutePlan_RouteLen = RouteLen2; break;
        case 3U: RoutePlan_Route = RouteWay3; RoutePlan_RouteLen = RouteLen3; break;
        case 4U:
        default: RoutePlan_Route = RouteWay4; RoutePlan_RouteLen = RouteLen4; break;
        }
    }

    /* 格前/格后起点模式不吃起点撞线 */
    s_dashArmed = (s_cfgStart == RP_START_GQ || s_cfgStart == RP_START_GH) ? 0U : 1U;
}

void RoutePlan_Start(void)
{
    /* GQ/GH 起点模式: 从对应属性段直接开表; 其余从表首开始 */
    if (s_cfgStart == RP_START_GH) {
        uint8_t i = RoutePlan_FindAttr(SEG_ATTR_OPEN_AFTER);
        s_idx = (i != 0xFFU) ? i : 0U;
    } else if (s_cfgStart == RP_START_GQ) {
        uint8_t i = RoutePlan_FindAttr(SEG_ATTR_OPEN_G9);
        s_idx = (i != 0xFFU) ? i : 0U;
    } else {
        s_idx = 0U;
    }
    s_segStartMm = Odometer_GetMm();
    s_active     = 1U;
}

void RoutePlan_Abort(void)
{
    s_active     = 0U;
    s_idx        = 0U;
    s_segStartMm = 0;
}

uint8_t RoutePlan_Active(void)
{
    return s_active;
}

/* ============================== 段状态 ============================== */
int32_t RoutePlan_SegLenMm(void)
{
    if (!s_active || s_idx >= RoutePlan_RouteLen) {
        return 0;
    }
    return RoutePlan_Route[s_idx].lenMm;
}

int32_t RoutePlan_SegDoneMm(void)
{
    if (!s_active) {
        return 0;
    }
    return Odometer_GetMm() - s_segStartMm;
}

int32_t RoutePlan_PeekTurnX10(void)
{
    int32_t t;
    if (!s_active || s_idx >= RoutePlan_RouteLen) {
        return 0;
    }
    t = RoutePlan_Route[s_idx].turnX10;
    if (s_mirror != 0U) {
        t = -t;
    }
    return t;
}

void RoutePlan_Advance(void)
{
    uint8_t prev;
    if (!s_active) {
        return;
    }
    prev = s_idx;
    s_idx++;

    /* 跳格段: 转完直接落到 SKIP_LAND 段 */
    if ((prev < RoutePlan_RouteLen) &&
        ((RoutePlan_Route[prev].attr & SEG_ATTR_SKIP_JUMP) != 0U)) {
        uint8_t land = RoutePlan_FindAttr(SEG_ATTR_SKIP_LAND);
        if (land != 0xFFU) {
            s_idx = land;
        }
    }
    if (s_idx >= RoutePlan_RouteLen) {
        s_active = 0U;
        return;
    }
    s_segStartMm = Odometer_GetMm();
}

uint8_t RoutePlan_IsG9Seg(void)
{
    return RoutePlan_HasAttr(SEG_ATTR_G9);
}

uint8_t RoutePlan_IsG9LongSeg(void)
{
    return RoutePlan_HasAttr(SEG_ATTR_G9_LONG);
}

uint8_t RoutePlan_IsG9StartSeg(void)
{
    return RoutePlan_HasAttr(SEG_ATTR_OPEN_G9);
}

uint8_t RoutePlan_IsAfterG9StartSeg(void)
{
    return RoutePlan_HasAttr(SEG_ATTR_OPEN_AFTER);
}

/* 是否在保护段内(保护段里禁止触发转弯) */
uint8_t RoutePlan_InGuard(void)
{
    int32_t  len;
    int32_t  d;
    int32_t  guardEnd;
    uint32_t attr;

    if (!s_active || s_idx >= RoutePlan_RouteLen) {
        return 0U;
    }
    attr = RoutePlan_CurAttr();
    len  = RoutePlan_Route[s_idx].lenMm;
    d    = RoutePlan_SegDoneMm();

    /* 起点模式起步段: 整段都是窗口 */
    if ((attr & (SEG_ATTR_OPEN_G9 | SEG_ATTR_OPEN_AFTER)) != 0U) {
        return 0U;
    }

    /* 九宫格: 普通格无保护; 800 共边段只有居中 [guardEnd, G9_GUARD_HI) 是保护段 */
    if ((attr & SEG_ATTR_G9) != 0U) {
        if ((attr & SEG_ATTR_G9_LONG) == 0U) {
            return 0U;
        }
        guardEnd = (len - (int32_t)RP_G9_MID_GUARD_MM) / 2;
        if ((d > guardEnd) && (d < (int32_t)RP_G9_GUARD_HI_MM)) {
            return 1U;
        }
        return 0U;
    }

    if (len < (int32_t)RP_SHORT_SEG_MM) {
        return 0U;
    }

    guardEnd = len - (int32_t)RoutePlan_Route[s_idx].guardMm;
    return (d < guardEnd) ? 1U : 0U;
}

/* 触发窗口起点(段内里程); 返回 0 表示整段都是窗口 */
int32_t RoutePlan_WindowStartMm(void)
{
    int32_t  len;
    uint32_t attr;

    if (!s_active || s_idx >= RoutePlan_RouteLen) {
        return 0;
    }
    attr = RoutePlan_CurAttr();
    len  = RoutePlan_Route[s_idx].lenMm;

    if ((attr & (SEG_ATTR_OPEN_G9 | SEG_ATTR_OPEN_AFTER)) != 0U) {
        return 0;
    }
    if ((attr & SEG_ATTR_G9) != 0U) {
        if ((attr & SEG_ATTR_G9_LONG) == 0U) {
            return 0;
        }
        return (int32_t)RP_G9_GUARD_HI_MM;
    }
    if (len < (int32_t)RP_SHORT_SEG_MM) {
        return 0;
    }
    return len - (int32_t)RoutePlan_Route[s_idx].guardMm;
}

uint8_t RoutePlan_GetSegIndex(void)
{
    return s_idx;
}

uint8_t RoutePlan_IsLastSeg(void)
{
    if (!s_active) {
        return 1U;
    }
    return (s_idx >= (uint8_t)(RoutePlan_RouteLen - 1U)) ? 1U : 0U;
}

/* 相对通用窗口起点的进度(负 = 还在保护段) */
int32_t RoutePlan_RemainInWindow(void)
{
    int32_t len;
    int32_t d;
    if (!s_active) {
        return 0;
    }
    len = RoutePlan_Route[s_idx].lenMm;
    d   = RoutePlan_SegDoneMm();

    return d - (len - (int32_t)RP_GUARD_MM);
}

/* 兜底上限里程: 有 HI_FIXED 用表里 hiMm, 九宫格/起步段不兜底, 其余 len+余量 */
int32_t RoutePlan_WindowHiMm(void)
{
    int32_t  len;
    uint32_t attr;
    if (!s_active || s_idx >= RoutePlan_RouteLen) {
        return 0;
    }
    attr = RoutePlan_CurAttr();
    if ((attr & SEG_ATTR_HI_FIXED) != 0U) {
        return (int32_t)RoutePlan_Route[s_idx].hiMm;
    }

    if ((attr & (SEG_ATTR_G9 | SEG_ATTR_OPEN_G9 | SEG_ATTR_OPEN_AFTER)) != 0U) {
        return 0x7FFFFFFF;
    }
    len = RoutePlan_Route[s_idx].lenMm;
    return len + (int32_t)RP_WINDOW_OVER_MM;
}

/* ============================== 运行期配置 ============================== */
void RoutePlan_SetMirror(uint8_t mir)
{
    s_mirror    = (mir != 0U) ? 1U : 0U;
    s_cfgMirror = s_mirror;
}

uint8_t RoutePlan_GetMirror(void)
{
    return s_mirror;
}

void RoutePlan_SetConfig(uint8_t mirror, uint8_t way, uint8_t start)
{
    /* start 参数保留兼容, 恒重置为全程(FULL) */
    (void)start;
    s_cfgMirror = (mirror != 0U) ? 1U : 0U;
    s_cfgWay    = ((way >= 1U) && (way <= 4U)) ? way : (uint8_t)RP_G9_VARIANT;
    s_cfgStart  = RP_START_FULL;
}

void RoutePlan_SetStart(uint8_t start)
{
    if ((start == RP_START_SKIP) || (start == RP_START_GQ) || (start == RP_START_GH)
        || (start == RP_START_FULL)) {
        s_cfgStart = start;
    }
}

uint8_t RoutePlan_GetWay(void)
{
    return s_cfgWay;
}

uint8_t RoutePlan_GetStart(void)
{
    return s_cfgStart;
}

void RoutePlan_SetDashArmed(uint8_t en)
{
    s_dashArmed = (en != 0U) ? 1U : 0U;
}

uint8_t RoutePlan_GetDashArmed(void)
{
    return s_dashArmed;
}
