#ifndef __ROUTEPLAN_H
#define __ROUTEPLAN_H

#include "stm32f10x.h"

/*
 * =====================================================================
 * RoutePlan —— M1 路线表（V2 四模块重构）
 * =====================================================================
 * 职责：存赛道、记里程、算保护段/触发窗口、提供下一节点角度。
 * **不读传感器、不碰电机。**
 *
 * 一句话目标：路线表是总指挥，只说"这段直走多少、下个弯多少度"；
 * 保护段里谁都不许转弯；出了保护段按灯数二选一（≤2 灯纠偏 / >2 灯触发）；
 * 只有触发命中才允许调转弯模块，转弯独占电机，转完交回路线表。
 *
 * 数据格式：每行 = 一段直线 + 段末转角。
 *   lenMm   本段直线长度 (mm)
 *   turnX10 本段末尾节点的转角 (0.1°, 正=右); 0 = 到最后一段
 *
 * 窗口规则（±200mm）：
 *   guardEnd = lenMm - 200
 *   InGuard  = (d < guardEnd)          段首到 len-200 只准直行
 *   触发窗口 = [guardEnd, lenMm + 200] 末尾 200 + 兜底 200
 *   d > lenMm + 200 仍未触发 → 兜底按表角度直接转弯 (flt=8)
 *   lenMm < 250 的短段：保护段长度 0，整段都是触发窗口
 * =====================================================================
 */

/* ---------------- 保护窗口参数 ---------------- */
#ifndef RP_GUARD_MM
#define RP_GUARD_MM             200     /* 段末前 200mm 起为触发窗口 (seg26 改用专属宏 RP_G26_GUARD_MM; 原 seg32) */
#endif
#ifndef RP_WINDOW_OVER_MM
#define RP_WINDOW_OVER_MM       200     /* 段末后 200mm 兜底 */
#endif
#ifndef RP_SHORT_SEG_MM
#define RP_SHORT_SEG_MM         250     /* 短于此值的段，保护段长度为 0 (2026-12-09: 400->250, 让九宫格300段仍有100mm保护段) */
#endif

/* ---------------- 出盒 45° 段专项适配（2026-12-09） ----------------
 * 段0 表长仍写 500mm，窗口下限用 RP_DIAG45_GUARD_MM=80 → guardEnd=420mm
 *   (2026-12-10: 50→80, guardEnd 450→420, 让 sd=436 的 S5S6 灯型落进检测窗)；
 * 兜底上限不用通用 len+200(=700)，固定 = RP_DIAG45_HI_MM=550mm
 *   (2026-12-10 由 600 改到 550, 早转少歪; 下面宏是当前唯一事实源)。
 * 段1 走满 RP_DIAG45B_HI_MM=139mm 即兜底转 43°（不认灯型; 2026-12-14 102->112, 2026-12-16 +20→132, +7→139）。
 * V3 净身: 这两个兜底上限已挪进 RoutePlan.c 路线表的 hiMm 列, 以表为准。
 * 只影响这两段；其余段仍用通用 len+RP_WINDOW_OVER_MM。 */
#ifndef RP_DIAG45_GUARD_MM
#define RP_DIAG45_GUARD_MM      80      /* 段0 保护段 = 500-80 = 420mm */
#endif
#ifndef RP_G26_GUARD_MM
#define RP_G26_GUARD_MM         100     /* seg26(进环岛 1260段) 专属保护段 = 1260-100 = 1160mm (原 seg32; 换17行表前移5→seg27, 2026-12-11 删E16再前移1→seg26, 值不变) */
#endif
#ifndef RP_G23_GUARD_MM
#define RP_G23_GUARD_MM         300     /* seg23(800段,左90) 专属保护段 = 800-300 = 500mm (原 seg29; 换表前移5→seg24, 删E16再前移1→seg23, 值不变) */
#endif
#ifndef RP_G30_GUARD_MM
#define RP_G30_GUARD_MM         300     /* seg30(500段,左18°) 专属保护段 = 500-300 = 200mm (原 seg36; 换表前移5→seg31, 删E16再前移1→seg30, 值不变) */
#endif
#ifndef RP_DIAG45_HI_MM
#define RP_DIAG45_HI_MM         550
#endif
#ifndef RP_DIAG45B_HI_MM
#define RP_DIAG45B_HI_MM        139     /* 段1(切角第二段)兜底上限: 132→139(2026-12-16 +7mm), 走满13.9cm兜底右转43° */
#endif
#ifndef RP_EXTRA_ADV_MM
#define RP_EXTRA_ADV_MM         33      /* 原 TurnCtl.h 的 TURN_SEG28_ADV_ADD_MM: 该段触发后额外预进 3.3cm; V3 挪进表里 */
#endif

/* ---------------- 九宫格段型 (V2.1 2026-12-09; V3 改为属性驱动) ----------------
 * V2.1 大改: 九宫格一段边 = 400mm(40cm), 共边合并段 = 800mm(80cm)。
 *   400 段: 整段都是触发窗口(InGuard 恒 0), 全程等灯型, 不设里程兜底。
 *   800 段: 居中 500mm 保护(只带纠偏直走, 不触发转弯);
 *           两端各 150mm = (800-500)/2, 跟 400 段一样等灯型触发。
 * 两类段的转角都从路线表 turnX10 取, 触发模块不再核对 ±900。
 * 里程兜底(flt=8)对九宫格段彻底作废: 纯靠灯型, 走不到也不转。
 * V3: 段身份改由表里的 SEG_ATTR_G9 / SEG_ATTR_G9_LONG / SEG_ATTR_G9_EXIT 表达,
 *     不再靠 RP_G9_FIRST_SEG / RP_G9_LAST_SEG 两个段号宏。 */
#ifndef RP_G9_MID_GUARD_MM
#define RP_G9_MID_GUARD_MM      500     /* 800 段居中保护长度, 前端 (800-500)/2=150mm 放行触发 */
#endif
#ifndef RP_G9_GUARD_HI_MM
#define RP_G9_GUARD_HI_MM       540     /* 800 段保护段上界(=触发窗口下限): 650→570→540 (2026-12-10) */
#endif

/* ---------------- 九宫格抽签表选择 (2026-12-13 用户定四套) ----------------
 * 比赛现场抽到哪套, 只改 RP_G9_VARIANT 这一个数字, 重新编译烧录即可。
 *   1 = ①468 (走格 4→6→8)
 *   2 = ②248 (走格 2→4→8)
 *   3 = ③138 (走格 1→3→8)
 *   4 = ④349 (走格 3→4→9)
 * 表里写的是无镜像基准角度; RP_MIRROR_DEFAULT / km1 仍按 PeekTurnX10 整体取反。
 */
#ifndef RP_G9_VARIANT
#define RP_G9_VARIANT          1U      /* 2026-12-16 18:29 白线九宫格①468 非镜像全程 */
#endif
#if (RP_G9_VARIANT < 1U) || (RP_G9_VARIANT > 4U)
#error "RP_G9_VARIANT 只能是 1/2/3/4"
#endif

/* ---------------- V4: 三维度运行期配置 ----------------
 * ① 镜像 mirror : r*=开 / l*=关        (r1..r4 / l1..l4 的前缀)
 * ② 走法 way    : 1..4 = ①468/②248/③138/④349  (r/l 后的数字, 强制全程起点)
 * ③ 起点 start  : FULL / SKIP / GQ / GH          (tg/gq/gh 单独命令)
 * 三个维度正交: r/l+数字只写①②并强制③=FULL; tg/gq/gh 只写③, 不动①②。
 * 配置层命令写、Init 不清; 每趟发车由 Init 从配置层恢复运行层。
 */
#define RP_START_FULL   0U   /* 全程: seg0 撞线开表, 跑完整路线 */
#define RP_START_SKIP   1U   /* 跳格: seg0 撞线开表, D 合段跳到落点 */
#define RP_START_GQ     2U   /* 格前: 不撞线, 从 OPEN_G9 段直接开表 */
#define RP_START_GH     3U   /* 格后: 不撞线, 从 OPEN_AFTER 段直接开表 */

/* ---------------- 段属性位 (V3 净身 2026-12-13) ----------------
 * 代码关心的是"这段是什么类型", 以前用"这段是第几行"来表达 —— 表一改段号全漂。
 * 现在把这些类型写进表里 (RoutePlan.c 每行的 attr 列), 其余模块只读属性:
 * 换表 / 增删段 / 调 guard, 只改 RoutePlan.c 顶部那张表, 别处一个字不用动。
 *
 * 触发语义(PatternTrigger 按位分支, 顺序与旧段号 if-else 链一致):
 *   OPEN_AFTER / OPEN_G9  起点模式起步段(整段触发窗口, 不计里程, 不兜底)
 *   G9                    九宫格段: 纯灯型触发, 无里程兜底
 *   G9_EXIT               出格段: 只认直角灯型, 不认 0xFF 梯形路口
 *   RUN3_DIAG             连续3灯 -> TRIG_DIAG45 (M型五边)
 *   DIAG45                出盒45°: S5S6/S3S4/任意3灯 -> TRIG_DIAG45
 *   NO_LAMP               不认任何灯型, 纯里程兜底
 *   WAIT_LOST             只有真丢线(0灯)才触发
 *   RUN3_R90              连续3灯 -> TRIG_RIGHT90 (直角弯三段)
 *   (无任何触发位)        通用: 丢线->OTHER / >=3灯判形状 / 1~2灯等待 */
#define SEG_ATTR_NONE        0x00000000u
#define SEG_ATTR_DIAG45      0x00000001u  /* 出盒45°灯型判据 */
#define SEG_ATTR_NO_LAMP     0x00000002u  /* 纯里程, 不认灯型 */
#define SEG_ATTR_WAIT_LOST   0x00000004u  /* 强制等真丢线 */
#define SEG_ATTR_RUN3_DIAG   0x00000008u  /* 连续3灯 -> TRIG_DIAG45 */
#define SEG_ATTR_RUN3_R90    0x00000010u  /* 连续3灯 -> TRIG_RIGHT90 */
#define SEG_ATTR_G9          0x00000020u  /* 九宫格段 */
#define SEG_ATTR_G9_LONG     0x00000040u  /* 九宫格 800 共边段(居中保护) */
#define SEG_ATTR_G9_EXIT     0x00000080u  /* 出格段(只认直角灯型) */
#define SEG_ATTR_MASK_LEFT   0x00000100u  /* 虚线干扰在左(非镜像) */
#define SEG_ATTR_MASK_RIGHT  0x00000200u  /* 虚线干扰在右(非镜像) */
#define SEG_ATTR_EXTRA_ADV   0x00000400u  /* 触发后额外预进 advAddMm */
#define SEG_ATTR_OPEN_G9     0x00000800u  /* 九宫格起点模式起步段 */
#define SEG_ATTR_OPEN_AFTER  0x00001000u  /* 九宫格后起点模式起步段 */
#define SEG_ATTR_POINT_FB    0x00002000u  /* 里程兜底用 TRIG_POINT 立即转 */
#define SEG_ATTR_HI_FIXED    0x00004000u  /* 兜底上限用 hiMm, 不用 len+200 */
#define SEG_ATTR_SKIP_JUMP   0x00008000u  /* 跳九宫格: 本段转完跳到 SKIP_LAND 段 */
#define SEG_ATTR_SKIP_LAND   0x00010000u  /* 跳九宫格: 落点段 */
#define SEG_ATTR_SPRINT      0x00020000u  /* 最后冲刺长直: 专用提速曲线(head200/长斜坡/无尾减速) */

/* ---------------- 发车起点开关 (V2.1 2026-12-09; V3 改为属性定位) ----------------
 * RP_START_AT_G9 = 0 (默认) = 初始起点: 从表首行开始跑完整路线, 发车撞白线后开表。
 * RP_START_AT_G9 = 1          = 九宫格起点: 从带 SEG_ATTR_OPEN_G9 的那一行开始跑,
 *   发车不撞线直接开表。该行(原 {1500,-450})在起点模式下变成"未知距离的直线":
 *   - 长度只做占位, 不计里程、不设兜底;
 *   - 整段都是触发窗口(InGuard 恒 0), 开局即进入触发等待;
 *   - ≥3 灯(进九宫格灯型)命中 -> 按表转 -450(左45°)进格, 预进 33mm。
 * 前面的行表里保留但跳过不跑; 九宫格及其后一切不动。
 * V3: 起步行不再写死段号, 由 Start() 扫表找 SEG_ATTR_OPEN_G9 定位。 */
#ifndef RP_START_AT_G9
#define RP_START_AT_G9          0U
#endif

/* ---------------- 九宫格后起点开关 (V2.115 2026-12-11; V3 改为属性定位) ----------------
 * RP_START_AT_AFTER_G9 = 0 = 沿用 V2.11 行为(由 RP_START_AT_G9 决定起点)。
 * RP_START_AT_AFTER_G9 = 1 = 九宫格后起点: 从带 SEG_ATTR_OPEN_AFTER 的那一行
 *   (出九宫格后那条 30cm 直线 {300,900}) 开始跑, 发车不撞线直接开表; 起点模式下
 *   同样按"未知距离的直线"处理: 长度只做占位, 不计里程、不设兜底;
 *   整段都是触发窗口(InGuard 恒 0), 开局即进入触发等待;
 *   直角灯型(S4S5+侧灯, 含 0xF0 右半全亮)命中 -> 按表转 +900(右90°), 预进 33mm。
 *   车可摆在这条直线的任意位置发车, 不受里程约束。
 * 优先级: 本宏=1 时覆盖 RP_START_AT_G9(无论后者取值)。 */
#ifndef RP_START_AT_AFTER_G9
#define RP_START_AT_AFTER_G9     0U   /* 2026-12-11 临时回初始起点验证 seg0 镜像改动; 验完改回 1U */
#endif

/* ---------------- 跳过九宫格开关 (V2.115 2026-12-11; V3 改为属性定位) ----------------
 * RP_SKIP_G9 = 0 (默认) = 沿用原路线, 九宫格整块照跑。
 * RP_SKIP_G9 = 1 = 跳九宫格(跳格版), 把两段焊成一条直线:
 *   原 {1500,-450}(到九宫格入口+左45°进格) 与原 {300,+900}(出格30cm+右90°)
 *   合并为一段 {1800,+900}: 直行 180cm 后右转90°(用出格那个弯, 去掉进格左45°);
 *   该合段带 SEG_ATTR_SKIP_JUMP, 转完在 Advance() 里直接跳到带 SEG_ATTR_SKIP_LAND
 *   的那一行(800/-900), 中间九宫格整块不跑。
 *   配合初始起点(RP_START_AT_G9=0 且 RP_START_AT_AFTER_G9=0)使用。
 * V3: 跳点/落点都由表里的属性位表达, 不再写死段号。 */
#ifndef RP_SKIP_G9
#define RP_SKIP_G9              1U   /* 2026-12-17 黑线跳格版: 跳九宫格 */
#endif

/* ---------------- 上电默认镜像开关 (V2.115 2026-12-11) ----------------
 * RP_MIRROR_DEFAULT = 0 = 常规赛道(上电 s_mirror=0), 同 V2.11 原行为。
 * RP_MIRROR_DEFAULT = 1 = 镜像版: 上电即 s_mirror=1, 所有转弯角度取反
 *   (PeekTurnX10 里 t=-t), 覆盖全程含九宫格; 运行时仍可用 km1/km0 临时切。
 * 注意: 静态初始值与 RoutePlan_Init() 两处都要用它, 否则 Init 会清零覆盖。 */
#ifndef RP_MIRROR_DEFAULT
#define RP_MIRROR_DEFAULT       0U   /* 2026-12-16 18:29 非镜像: 上电 s_mirror=0 常规赛道 */
#endif

/* 路线段格式 (V3: 加 4 列, 段类型/保护段/预进/兜底上限全部进表) */
typedef struct {
    int32_t  lenMm;     /* 本段直线长度 mm */
    int32_t  turnX10;   /* 本段末尾节点转角, 0.1°, 正=右; 0=到最后一段 */
    uint16_t guardMm;   /* 段末保护长度: guardEnd = lenMm - guardMm; 短段(<RP_SHORT_SEG_MM)恒为整段触发 */
    int16_t  advAddMm;  /* 触发后额外预进 mm(有符号,可正可负), 叠加在 TurnCtl 基准预进(45°档15/90°档33/丢线20)之上 */
    uint16_t hiMm;      /* SEG_ATTR_HI_FIXED 时生效: 本段里程兜底上限(不用 len+RP_WINDOW_OVER_MM) */
    uint32_t attr;      /* SEG_ATTR_* 位组合: 这段"是什么类型" */
} RouteSeg_t;

/* ---------------- 决赛全程路线表 ----------------
 * 由 Grid9_FinalRoute[] (V1) 平移而来，数值不变，只改格式：
 * 每一行 = "直走多少 + 段末转多少度"，V3 再带上这段的行为属性。
 * 触发模块在窗口内认灯型（直角/其他）决定"何时转"，角度问本表要。
 */
/* V4: 四套走法表 + 跳格表; 当前表由配置层在运行期选定。
 * RoutePlan_Route 保留为"当前表"的兼容别名(指针), RoutePlan_RouteLen 保留为变量。 */
extern const RouteSeg_t *RoutePlan_Route;
extern uint8_t           RoutePlan_RouteLen;

/* ---------------- API ---------------- */
void     RoutePlan_Init(void);
void     RoutePlan_Start(void);           /* 由起点撞线调用 */
void     RoutePlan_Abort(void);           /* 停车复位 */
uint8_t  RoutePlan_Active(void);
int32_t  RoutePlan_SegLenMm(void);        /* 当前段总长 mm */
int32_t  RoutePlan_SegDoneMm(void);       /* 当前段已走 mm = Odometer_GetMm() - 段起点 */
int32_t  RoutePlan_PeekTurnX10(void);     /* 下一节点角度, 给触发核对 */
void     RoutePlan_Advance(void);         /* 转弯完成后进下一段, 记录新段起点里程 */
uint8_t  RoutePlan_InGuard(void);         /* 1=保护段内 */
int32_t  RoutePlan_WindowStartMm(void);   /* 触发窗口起点(段内里程 mm); 整段窗口=0 */
uint8_t  RoutePlan_GetSegIndex(void);     /* 仅供日志/串口观测, 控制逻辑一律读属性 */
uint8_t  RoutePlan_IsLastSeg(void);       /* 1=已到最后一段 */
uint8_t  RoutePlan_IsG9Seg(void);         /* 1=当前段带 SEG_ATTR_G9 */
uint8_t  RoutePlan_IsG9LongSeg(void);     /* 1=九宫格 800 共边段(居中500保护) */
uint8_t  RoutePlan_IsG9StartSeg(void);    /* 1=九宫格起点模式下的起步段(整段触发/不计里程) */
uint8_t  RoutePlan_IsAfterG9StartSeg(void); /* 1=九宫格后起点模式下的起步段(整段触发/不计里程) */
int32_t  RoutePlan_RemainInWindow(void);  /* 触发窗口内已走(负=还没到窗口) */
int32_t  RoutePlan_WindowHiMm(void);      /* 本段兜底上限里程(九宫格段=INT32_MAX, 不兜底) */

/* ---- V3 段属性读取: 其他模块只问"这段是什么类型", 不问"这段是第几行" ---- */
uint32_t RoutePlan_CurAttr(void);         /* 当前段属性位(起点模式宏未开的 OPEN 位已滤掉) */
uint8_t  RoutePlan_HasAttr(uint32_t bits);/* 当前段是否含任一指定属性位 */
int16_t  RoutePlan_CurAdvAddMm(void);     /* 当前段触发后额外预进 mm(有符号, 无则 0) */

/* 镜像赛道开关：km1/km0 运行时取反，覆盖所有写死方向的转弯 */
void     RoutePlan_SetMirror(uint8_t mir);
uint8_t  RoutePlan_GetMirror(void);

/* ---- V4 三维度配置 API (命令写配置层, 下次发车生效) ---- */
void     RoutePlan_SetConfig(uint8_t mirror, uint8_t way, uint8_t start); /* l/r + 数字: 强制 start=FULL */
void     RoutePlan_SetStart(uint8_t start);        /* tg/gq/gh: 只改起点, 不动 mirror/way */
uint8_t  RoutePlan_GetWay(void);
uint8_t  RoutePlan_GetStart(void);

/* 起点撞线预置开关：kz1/kz0 */
void     RoutePlan_SetDashArmed(uint8_t en);
uint8_t  RoutePlan_GetDashArmed(void);

#endif /* __ROUTEPLAN_H */
