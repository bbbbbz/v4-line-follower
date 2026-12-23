/*
 * =====================================================================
 * RoutePlan.c —— M1 路线表（V2 四模块重构）
 * 由 Grid9.c/h (V1) 的表与里程部分平移而来。
 * 职责：存赛道、记里程、算保护段/窗口、提供下一节点角度。
 * **不读传感器、不碰电机。**
 * =====================================================================
 */

#include "RoutePlan.h"
#include "Odometer.h"

/*
 * =====================================================================
 * 决赛全程路线表 —— 由 Grid9_FinalRoute[] (V1) 平移而来，数值不变。
 * =====================================================================
 * 每一行 = "直走多少 mm + 段末转多少度(0.1°, 正=右)" + 这段的行为属性。
 * turnX10 = 0 表示最后一段（走完即停）。
 *
 * 起点: 发车摆在盲盒里, 盲走至 8 路全压线, 本表从"全压线之后"开始。
 * 单位: 用户口述的厘米一律 ×10 转成 mm。
 *
 * V3 (2026-12-13 净身): 每行多 4 列 —— guardMm / advAddMm / hiMm / attr。
 *   以前散在 5 个文件 15+ 处的 `seg==N` 判断, 现在全部变成读 attr 位。
 *   **以后换表/增删段/调 guard, 只改这张表, 其余模块一个字不用动。**
 *
 * 触发语义(由 PatternTrigger 按 attr 实现)：
 *   - 直角(90°)弯靠"直角灯型/连续3灯"触发，角度一律从表 turnX10 取；
 *   - 其他角度(45°/72°/108°/120°)靠"异常灯型/丢线/里程"触发，角度由表给。
 * =====================================================================
 */
/* ====================================================================
 * V4: 五张表由宏拼装 —— 公共段(A/B/C 与 F/G/H/I)只写一次, 走法只换 D+E。
 *   四张走法表: RouteWay1(①468) / Way2(②248) / Way3(③138) / Way4(④349)
 *   一张跳格表: RouteSkip  (D 段焊成 1800/+900, 跳过 E)
 * 改公共段: 只改 RP_ROUTE_HEAD / RP_ROUTE_TAIL, 五张表同时生效。
 * 改某套走法: 只改对应的 RP_Dn / RP_En 宏。
 * ==================================================================== */

/* ---------- 表头 A/B/C: 盲盒出发 + 178长直 + 三角形三次左120° ---------- */
#define RP_ROUTE_HEAD                                                        \
    /* A. 盲盒出发: 段0 见三灯右转45°, 段1 走满139mm 兜底右转43° (2026-12-16 112+20+7) */       \
    {  500,  450, RP_DIAG45_GUARD_MM, 0, RP_DIAG45_HI_MM,                  \
       SEG_ATTR_DIAG45 | SEG_ATTR_POINT_FB | SEG_ATTR_HI_FIXED },            \
    {  139,  430, 0, 0, RP_DIAG45B_HI_MM,                                   \
       SEG_ATTR_NO_LAMP | SEG_ATTR_POINT_FB | SEG_ATTR_HI_FIXED },           \
    /* B. 178长直 + 三角形第1条边合并 (advAddMm=-13: 丢线预进 20→7mm) */    \
    { 2280, -1200, RP_GUARD_MM, -13, 0, SEG_ATTR_WAIT_LOST },                \
    /* C. 三角形环岛: 三次左转120° (强制等真丢线) */                       \
    {  500, -1200, RP_GUARD_MM, -13, 0, SEG_ATTR_WAIT_LOST },                \
    {  800, -1200, RP_GUARD_MM,  -8, 0, SEG_ATTR_WAIT_LOST },

/* ---------- 表尾 F/G/H/I: 出格→八字→冲刺 ---------- */
#define RP_ROUTE_TAIL                                                        \
    /* F. 出格 -> 八字: 30右/80左/90左/140右 (连续3灯触发) */              \
    {  300,   900, RP_GUARD_MM,   0, 0, SEG_ATTR_OPEN_AFTER },               \
    {  800,  -900, RP_G23_GUARD_MM, 0, 0,                                   \
       SEG_ATTR_RUN3_R90 | SEG_ATTR_MASK_LEFT | SEG_ATTR_SKIP_LAND },         \
    {  900,  -900, RP_GUARD_MM,   0, 0, SEG_ATTR_RUN3_R90 | SEG_ATTR_MASK_RIGHT }, \
    { 1400,   900, RP_GUARD_MM,   0, 0, SEG_ATTR_RUN3_R90 | SEG_ATTR_MASK_RIGHT }, \
    /* G/H. 八字环岛 M 形五边 (连续3灯) */                                  \
    { 1260,   625, RP_G26_GUARD_MM, 0, 0, SEG_ATTR_RUN3_DIAG },              \
    {  500,   745, RP_GUARD_MM,     0, 0, SEG_ATTR_RUN3_DIAG },              \
    {  500, -1080, RP_GUARD_MM, RP_EXTRA_ADV_MM, 0,                         \
       SEG_ATTR_RUN3_DIAG | SEG_ATTR_EXTRA_ADV },                            \
    {  500,   820, RP_GUARD_MM,     0, 0, SEG_ATTR_RUN3_DIAG },              \
    {  500,  -180, RP_G30_GUARD_MM, 0, 0, SEG_ATTR_RUN3_DIAG },              \
    {  150,   900, 0,               0, 0, SEG_ATTR_NONE },                   \
    /* I. 最后冲刺 */                                                        \
    { 8000,     0, RP_GUARD_MM,     0, 0, SEG_ATTR_SPRINT }

/* ---------- D 段: 到九宫格入口 (入格角度随走法) ---------- */
/* ①468 下入格 +450 / ②248 上入格 -450 / ③138 上入格 -450 / ④349 下入格 +450 */
#define RP_D1  { 1500,   450, RP_GUARD_MM, 0, 0, SEG_ATTR_OPEN_G9 },
#define RP_D2  { 1500,  -450, RP_GUARD_MM, 0, 0, SEG_ATTR_OPEN_G9 },
#define RP_D3  { 1500,  -450, RP_GUARD_MM, 0, 0, SEG_ATTR_OPEN_G9 },
#define RP_D4  { 1500,   450, RP_GUARD_MM, 0, 0, SEG_ATTR_OPEN_G9 },
/* 跳格 D 段: 180cm 合段 + 右转90°, 带 SKIP_JUMP */
#define RP_DSKIP { 1800,  900, RP_GUARD_MM, 0, 0, SEG_ATTR_SKIP_JUMP },

/* ---------- E 段: 四套九宫格走法 (角度为无镜像基准, 右转=+900) ----------
 * 400 段=SEG_ATTR_G9(整段触发) / 800 段=+G9_LONG(居中500保护) / 末行+G9_EXIT。
 * ①468 只有 15 行, 其余 16 行。改走法只改这四块。 */
#define RP_E1                                                                \
    {  800,  -900, 0, 0, 0, SEG_ATTR_G9 | SEG_ATTR_G9_LONG },                \
    {  400,  -900, 0, 0, 0, SEG_ATTR_G9 },  \
    {  400,  -900, 0, 0, 0, SEG_ATTR_G9 },  \
    {  400,  -900, 0, 0, 0, SEG_ATTR_G9 },  \
    {  400,  -900, 0, 0, 0, SEG_ATTR_G9 },  \
    {  800,   900, 0, 0, 0, SEG_ATTR_G9 | SEG_ATTR_G9_LONG },                \
    {  400,   900, 0, 0, 0, SEG_ATTR_G9 },  \
    {  400,   900, 0, 0, 0, SEG_ATTR_G9 },  \
    {  400,   900, 0, 0, 0, SEG_ATTR_G9 },  \
    {  800,  -900, 0, 0, 0, SEG_ATTR_G9 | SEG_ATTR_G9_LONG },                \
    {  400,  -900, 0, 0, 0, SEG_ATTR_G9 },  \
    {  400,  -900, 0, 0, 0, SEG_ATTR_G9 },  \
    {  400,  -900, 0, 0, 0, SEG_ATTR_G9 },  \
    {  400,   900, 0, 0, 0, SEG_ATTR_G9 },  \
    {  400,  -450, 0, 0, 0, SEG_ATTR_G9 | SEG_ATTR_G9_EXIT },

#define RP_E2                                                                \
    {  400,   900, 0, 0, 0, SEG_ATTR_G9 },  \
    {  400,  -900, 0, 0, 0, SEG_ATTR_G9 },  \
    {  400,  -900, 0, 0, 0, SEG_ATTR_G9 },  \
    {  400,  -900, 0, 0, 0, SEG_ATTR_G9 },  \
    {  400,  -900, 0, 0, 0, SEG_ATTR_G9 },  \
    {  800,   900, 0, 0, 0, SEG_ATTR_G9 | SEG_ATTR_G9_LONG },                \
    {  400,   900, 0, 0, 0, SEG_ATTR_G9 },  \
    {  400,   900, 0, 0, 0, SEG_ATTR_G9 },  \
    {  400,   900, 0, 0, 0, SEG_ATTR_G9 },  \
    {  400,  -900, 0, 0, 0, SEG_ATTR_G9 },  \
    {  400,   900, 0, 0, 0, SEG_ATTR_G9 },  \
    {  400,   900, 0, 0, 0, SEG_ATTR_G9 },  \
    {  400,   900, 0, 0, 0, SEG_ATTR_G9 },  \
    {  400,   900, 0, 0, 0, SEG_ATTR_G9 },  \
    {  800,   900, 0, 0, 0, SEG_ATTR_G9 | SEG_ATTR_G9_LONG },                \
    {  400,  -450, 0, 0, 0, SEG_ATTR_G9 | SEG_ATTR_G9_EXIT },

#define RP_E3                                                                \
    {  400,   900, 0, 0, 0, SEG_ATTR_G9 },  \
    {  400,   900, 0, 0, 0, SEG_ATTR_G9 },  \
    {  400,   900, 0, 0, 0, SEG_ATTR_G9 },  \
    {  400,   900, 0, 0, 0, SEG_ATTR_G9 },  \
    {  800,   900, 0, 0, 0, SEG_ATTR_G9 | SEG_ATTR_G9_LONG },                \
    {  400,  -900, 0, 0, 0, SEG_ATTR_G9 },  \
    {  400,  -900, 0, 0, 0, SEG_ATTR_G9 },  \
    {  400,  -900, 0, 0, 0, SEG_ATTR_G9 },  \
    {  400,  -900, 0, 0, 0, SEG_ATTR_G9 },  \
    {  800,   900, 0, 0, 0, SEG_ATTR_G9 | SEG_ATTR_G9_LONG },                \
    {  400,  -900, 0, 0, 0, SEG_ATTR_G9 },  \
    {  400,  -900, 0, 0, 0, SEG_ATTR_G9 },  \
    {  400,  -900, 0, 0, 0, SEG_ATTR_G9 },  \
    {  400,   900, 0, 0, 0, SEG_ATTR_G9 },  \
    {  400,   900, 0, 0, 0, SEG_ATTR_G9 },  \
    {  400,  -450, 0, 0, 0, SEG_ATTR_G9 | SEG_ATTR_G9_EXIT },

#define RP_E4                                                                \
    {  400,  -900, 0, 0, 0, SEG_ATTR_G9 },  \
    {  400,   900, 0, 0, 0, SEG_ATTR_G9 },  \
    {  400,   900, 0, 0, 0, SEG_ATTR_G9 },  \
    {  400,   900, 0, 0, 0, SEG_ATTR_G9 },  \
    {  400,   900, 0, 0, 0, SEG_ATTR_G9 },  \
    {  800,  -900, 0, 0, 0, SEG_ATTR_G9 | SEG_ATTR_G9_LONG },                \
    {  400,   900, 0, 0, 0, SEG_ATTR_G9 },  \
    {  400,   900, 0, 0, 0, SEG_ATTR_G9 },  \
    {  400,   900, 0, 0, 0, SEG_ATTR_G9 },  \
    {  400,  -900, 0, 0, 0, SEG_ATTR_G9 },  \
    {  800,  -900, 0, 0, 0, SEG_ATTR_G9 | SEG_ATTR_G9_LONG },                \
    {  400,  -900, 0, 0, 0, SEG_ATTR_G9 },  \
    {  400,  -900, 0, 0, 0, SEG_ATTR_G9 },  \
    {  400,  -900, 0, 0, 0, SEG_ATTR_G9 },  \
    {  400,  -900, 0, 0, 0, SEG_ATTR_G9 },  \
    {  400,   450, 0, 0, 0, SEG_ATTR_G9 | SEG_ATTR_G9_EXIT },

/* ---------- 五张完整表 ---------- */
const RouteSeg_t RouteWay1[]  = { RP_ROUTE_HEAD RP_D1  RP_E1 RP_ROUTE_TAIL };
const RouteSeg_t RouteWay2[]  = { RP_ROUTE_HEAD RP_D2  RP_E2 RP_ROUTE_TAIL };
const RouteSeg_t RouteWay3[]  = { RP_ROUTE_HEAD RP_D3  RP_E3 RP_ROUTE_TAIL };
const RouteSeg_t RouteWay4[]  = { RP_ROUTE_HEAD RP_D4  RP_E4 RP_ROUTE_TAIL };
const RouteSeg_t RouteSkip[]  = { RP_ROUTE_HEAD RP_DSKIP RP_E4 RP_ROUTE_TAIL };

const uint8_t RouteLen1 = (uint8_t)(sizeof(RouteWay1) / sizeof(RouteWay1[0]));
const uint8_t RouteLen2 = (uint8_t)(sizeof(RouteWay2) / sizeof(RouteWay2[0]));
const uint8_t RouteLen3 = (uint8_t)(sizeof(RouteWay3) / sizeof(RouteWay3[0]));
const uint8_t RouteLen4 = (uint8_t)(sizeof(RouteWay4) / sizeof(RouteWay4[0]));
const uint8_t RouteLenSkip = (uint8_t)(sizeof(RouteSkip) / sizeof(RouteSkip[0]));

/* 当前表指针 + 长度 (运行层, Init 由配置层选定) */
const RouteSeg_t *RoutePlan_Route = RouteWay1;
uint8_t           RoutePlan_RouteLen = RouteLen1;

/* ---------------- 配置层 (命令写这里, Init 不清, 掉电丢失) ----------------
 * 上电默认 = ④349 + 镜像关 + 跳格(黑线跳格版)。命令只改这里。
 * 2026-12-15: 用户要求切黑线跳格版, LINE_ACTIVE_LEVEL 已由 line_switch.py 置 1,
 * 这里把起点默认改为 SKIP, 使掉电后仍是跳格; 蓝牙 tg/gq/gh 仍可临时覆盖,
 * r1..r4 / l1..l4 会强制回全程(与 V4 安全门语义一致)。
 */
static uint8_t s_cfgMirror = (uint8_t)RP_MIRROR_DEFAULT;
static uint8_t s_cfgWay    = (uint8_t)RP_G9_VARIANT;
static uint8_t s_cfgStart  = RP_START_SKIP;   /* 2026-12-17 黑线跳格版: 上电默认跳格 */

/* ---------------- 运行层 (每趟由 Init 从配置层恢复) ---------------- */
static uint8_t  s_active    = 0U;
static uint8_t  s_idx       = 0U;
static int32_t  s_segStartMm = 0;
static uint8_t  s_mirror    = 0U;
static uint8_t  s_dashArmed = 1U;

/* ---------------- 段属性工具 (V3) ---------------- */

/*
 * 扫表找第一行带指定属性位的段。找不到返回 0xFF。
 * 起点模式/跳九宫格的起步行、落点行都靠它定位, 不再写死段号。
 */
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

/*
 * 当前段属性位。起点模式宏没开的 OPEN 位在这里滤掉 —— 表里那几个位是"这段
 * 在某模式下会变成起步段"的声明, 模式没开就不该生效, 段照走原逻辑。
 */
uint32_t RoutePlan_CurAttr(void)
{
    uint32_t a;
    if (!s_active || s_idx >= RoutePlan_RouteLen) {
        return SEG_ATTR_NONE;
    }
    a = RoutePlan_Route[s_idx].attr;
    /* V4: OPEN 位只在本模式声明生效时保留 (运行期查 s_cfgStart, 无 mode==N) */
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

int16_t RoutePlan_CurAdvAddMm(void)
{
    if (!s_active || s_idx >= RoutePlan_RouteLen) {
        return 0;
    }
    return RoutePlan_Route[s_idx].advAddMm;
}

/* ---------------- 公共接口 ---------------- */

void RoutePlan_Init(void)
{
    s_active     = 0U;
    s_idx        = 0U;
    s_segStartMm = 0;
    /* 运行层从配置层恢复 —— 命令设的值不会被发车冲掉 */
    s_mirror = s_cfgMirror;

    /* 选表: 跳格 -> RouteSkip; 其余按走法号选 Way1..4 (查表, 无 if(mode==) 散落) */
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

    /* 撞线预置: 全程/跳格 = 撞线; 格前/格后 = 不撞线直接开表 */
    s_dashArmed = (s_cfgStart == RP_START_GQ || s_cfgStart == RP_START_GH) ? 0U : 1U;
}

void RoutePlan_Start(void)
{
    /* 起点定位: 查配置层的 start, 属性驱动 FindAttr (无写死段号) */
    if (s_cfgStart == RP_START_GH) {
        uint8_t i = RoutePlan_FindAttr(SEG_ATTR_OPEN_AFTER);
        s_idx = (i != 0xFFU) ? i : 0U;
    } else if (s_cfgStart == RP_START_GQ) {
        uint8_t i = RoutePlan_FindAttr(SEG_ATTR_OPEN_G9);
        s_idx = (i != 0xFFU) ? i : 0U;
    } else {
        s_idx = 0U;   /* 全程 / 跳格: 表首行(撞线后)开始 */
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
    /* 跳九宫格: 纯属性判断 —— 只有跳格表的 D 段带 SKIP_JUMP, 走法表都没有。
     * 转完 -> 直接跳到带 SEG_ATTR_SKIP_LAND 的行, 中间九宫格整块不跑。 */
    if ((prev < RoutePlan_RouteLen) &&
        ((RoutePlan_Route[prev].attr & SEG_ATTR_SKIP_JUMP) != 0U)) {
        uint8_t land = RoutePlan_FindAttr(SEG_ATTR_SKIP_LAND);
        if (land != 0xFFU) {
            s_idx = land;
        }
    }
    if (s_idx >= RoutePlan_RouteLen) {
        /* 跑完最后一段，停表 */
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

/*
 * 九宫格起点段判定: 当前段带 SEG_ATTR_OPEN_G9 且宏 RP_START_AT_G9=1 时为真。
 * (CurAttr 已按宏过滤, 宏=0 时恒 0)
 * 这段在九宫格起点模式下是"未知距离的直线": 整段触发窗口 + 不计里程 + 不兜底。
 */
uint8_t RoutePlan_IsG9StartSeg(void)
{
    return RoutePlan_HasAttr(SEG_ATTR_OPEN_G9);
}

/*
 * 九宫格后起点段判定: 当前段带 SEG_ATTR_OPEN_AFTER 且宏 RP_START_AT_AFTER_G9=1 时为真。
 * 这段在起点模式下是"未知距离的直线": 整段触发窗口 + 不计里程 + 不兜底。
 */
uint8_t RoutePlan_IsAfterG9StartSeg(void)
{
    return RoutePlan_HasAttr(SEG_ATTR_OPEN_AFTER);
}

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

    /* 两个起点模式的起步段: 整段都是触发窗口(开局即等灯型) */
    if ((attr & (SEG_ATTR_OPEN_G9 | SEG_ATTR_OPEN_AFTER)) != 0U) {
        return 0U;
    }

    /* ---- 九宫格段型 --------------------------------------------
     * 400 段(只有 SEG_ATTR_G9): 整段都是触发窗口 -> 恒 0, 全程等灯型。
     * 800 段(再加 SEG_ATTR_G9_LONG): 前端 150mm + 居中保护 + 尾部放行触发。
     *   d < 150 或 d >= RP_G9_GUARD_HI_MM(540) -> 触发窗口(0);
     *   中间 [150,540) -> 保护(1)。(2026-12-10: 上界 650→570→540) */
    if ((attr & SEG_ATTR_G9) != 0U) {
        if ((attr & SEG_ATTR_G9_LONG) == 0U) {
            return 0U;   /* 400 段: 全程等待触发 */
        }
        guardEnd = (len - (int32_t)RP_G9_MID_GUARD_MM) / 2;  /* (800-500)/2 = 150 */
        if ((d > guardEnd) && (d < (int32_t)RP_G9_GUARD_HI_MM)) {
            return 1U;   /* 保护: 只带纠偏直走 */
        }
        return 0U;       /* 两端: 触发窗口 */
    }

    /* 短段(保护段长度 0): 整段都是触发窗口 */
    if (len < (int32_t)RP_SHORT_SEG_MM) {
        return 0U;
    }
    /* 其余段: 保护段长度直接读表里的 guardMm 列。
     *   出盒45°=RP_DIAG45_GUARD_MM(80)、800段左90=RP_G23_GUARD_MM(300)、
     *   进环岛1260段=RP_G26_GUARD_MM(100)、500段左18°=RP_G30_GUARD_MM(300)、
     *   其余=RP_GUARD_MM(200)。改保护段只改表里那一格, 不用追段号。 */
    guardEnd = len - (int32_t)RoutePlan_Route[s_idx].guardMm;
    return (d < guardEnd) ? 1U : 0U;
}

/*
 * 触发窗口起点(段内里程 mm): 与 RoutePlan_InGuard() 的 guardEnd 同一口径。
 *   起点模式段 / 九宫格400 / 短段(<250): 整段窗口 -> 0
 *   九宫格800: 段尾窗口从 RP_G9_GUARD_HI_MM(540) 起
 *   其余: len - 表里 guardMm 列
 * V1.115 进弯前减速用它算"离窗口还有多远"。
 */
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

int32_t RoutePlan_RemainInWindow(void)
{
    int32_t len;
    int32_t d;
    if (!s_active) {
        return 0;
    }
    len = RoutePlan_Route[s_idx].lenMm;
    d   = RoutePlan_SegDoneMm();
    /* 返回"进入窗口后已走" = d - (len - RP_GUARD_MM) */
    return d - (len - (int32_t)RP_GUARD_MM);
}

/*
 * 本段兜底上限里程：d 超过它仍未触发 -> main 兜底按表角度转弯。
 *   带 SEG_ATTR_HI_FIXED 的段: 用表里的 hiMm 列(出盒45°=RP_DIAG45_HI_MM,
 *     切角第二段=RP_DIAG45B_HI_MM), 不用通用 len+200;
 *   九宫格段 + 两个起点模式起步段: 返回 INT32_MAX = 永不兜底, 纯靠灯型触发;
 *   其余段沿用通用 len + RP_WINDOW_OVER_MM(200)。
 */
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
    /* 九宫格段 + 两个起点段: 纯靠灯型, 不兜底 */
    if ((attr & (SEG_ATTR_G9 | SEG_ATTR_OPEN_G9 | SEG_ATTR_OPEN_AFTER)) != 0U) {
        return 0x7FFFFFFF;
    }
    len = RoutePlan_Route[s_idx].lenMm;
    return len + (int32_t)RP_WINDOW_OVER_MM;
}

void RoutePlan_SetMirror(uint8_t mir)
{
    s_mirror    = (mir != 0U) ? 1U : 0U;
    s_cfgMirror = s_mirror;   /* V4: 同步配置层, 老 km1/km0 也不被发车冲掉 */
}

uint8_t RoutePlan_GetMirror(void)
{
    return s_mirror;
}

/* ---- V4 三维度配置 API: 命令只写配置层, 下次发车生效 ---- */
void RoutePlan_SetConfig(uint8_t mirror, uint8_t way, uint8_t start)
{
    (void)start;   /* r/l+数字固定全程起点, 参数保留仅为 API 对称 */
    s_cfgMirror = (mirror != 0U) ? 1U : 0U;
    s_cfgWay    = ((way >= 1U) && (way <= 4U)) ? way : (uint8_t)RP_G9_VARIANT;
    s_cfgStart  = RP_START_FULL;   /* r/l + 数字: 强制全程起点 */
}

void RoutePlan_SetStart(uint8_t start)
{
    if ((start == RP_START_SKIP) || (start == RP_START_GQ) || (start == RP_START_GH)
        || (start == RP_START_FULL)) {
        s_cfgStart = start;        /* tg/gq/gh: 只改起点, 不动 mirror/way */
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
