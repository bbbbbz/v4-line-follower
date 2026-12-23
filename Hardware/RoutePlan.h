#ifndef __ROUTEPLAN_H
#define __ROUTEPLAN_H

#include "stm32f10x.h"

/*
 * =====================================================================
 * RoutePlan —— 路线表与里程窗口(纯数据, 不读传感器、不碰电机)
 * ---------------------------------------------------------------------
 * 所属层次 : 规划层
 * 调用节拍 : 查询式; Advance() 在每次转弯完成后调用
 * 输入     : Odometer_GetMm() 累计里程
 * 输出     : 当前段长度/转角/属性、保护段与触发窗口、当前走法与起点模式
 * 关键参数 : 四套九宫格走法表 RP_G9_VARIANT(1..4) · 镜像 RP_MIRROR_DEFAULT
 * 硬件依赖 : 无
 * =====================================================================
 * 每段 = 一段直线 + 段末转角:
 *   lenMm   本段直线长度(mm)
 *   turnX10 段末转角(0.1°, 正 = 右转); 镜像时整体取反
 *
 * 窗口规则(通用段):
 *   guardEnd = lenMm - guardMm
 *   [0, guardEnd)              保护段: 只准直行
 *   [guardEnd, len + 200]      触发窗口: 等灯型触发
 *   len + 200 仍未触发         兜底按表角度转(flt=8)
 *   短段(len < RP_SHORT_SEG_MM) 无保护段, 整段都是触发窗口
 * 九宫格段(G9): 纯灯型触发, 无里程兜底; 800 共边长段居中保护 RP_G9_MID_GUARD_MM。
 * 起点模式起步段(OPEN_G9/OPEN_AFTER): 整段触发, 不计里程。
 *
 * 运行期三维度配置(配置层由命令写入, 每趟发车 RoutePlan_Init 恢复):
 *   mirror 镜像 l/r · way 走法 1..4 · start 起点 FULL/SKIP/GQ/GH
 */

/* ---------------- 保护窗口参数 ---------------- */
#ifndef RP_GUARD_MM
#define RP_GUARD_MM             200   /* 通用段末保护长度(mm) */
#endif
#ifndef RP_WINDOW_OVER_MM
#define RP_WINDOW_OVER_MM       200   /* 兜底窗口超出段长的余量(mm) */
#endif
#ifndef RP_SHORT_SEG_MM
#define RP_SHORT_SEG_MM         250   /* 短于该长度的段没有保护段 */
#endif

/* ---------------- 个别段专属保护/兜底参数 ---------------- */
#ifndef RP_DIAG45_GUARD_MM
#define RP_DIAG45_GUARD_MM      80    /* 段0(出盒45°)保护长度 */
#endif
#ifndef RP_DIAG45_HI_MM
#define RP_DIAG45_HI_MM         550   /* 段0 兜底上限(mm) */
#endif
#ifndef RP_DIAG45B_HI_MM
#define RP_DIAG45B_HI_MM        116   /* 段1(切角第二段)兜底上限(mm) */
#endif
#ifndef RP_G26_GUARD_MM
#define RP_G26_GUARD_MM         100   /* 进环岛 1260mm 段保护长度 */
#endif
#ifndef RP_G23_GUARD_MM
#define RP_G23_GUARD_MM         450   /* 出格后第二段 800mm 保护长度 */
#ifndef RP_G23_HI_MM
#define RP_G23_HI_MM            1050  /* 出格后第二段 800mm 兜底上限 */
#endif
#endif
#ifndef RP_G30_GUARD_MM
#define RP_G30_GUARD_MM         300   /* 500mm 段(左 18°)保护长度 */
#endif
#ifndef RP_EXTRA_ADV_MM
#define RP_EXTRA_ADV_MM         16    /* M 型第三边触发后额外预进(mm) */
#endif
#ifndef RP_G28_ADV_ADD_MM
#define RP_G28_ADV_ADD_MM       10    /* M 型第四边触发后额外预进(mm) */
#endif

/* ---------------- 九宫格保护参数 ---------------- */
#ifndef RP_G9_MID_GUARD_MM
#define RP_G9_MID_GUARD_MM      500   /* 800mm 共边段居中保护长度 */
#endif
#ifndef RP_G9_GUARD_HI_MM
#define RP_G9_GUARD_HI_MM       420   /* 800mm 段保护上界, 也是触发窗口起点 */
#endif

/* ---------------- 九宫格走法选择(编译期默认, build_matrix.py 会临时改写) ----------------
 * 1 = ① 4->6->8   2 = ② 2->4->8   3 = ③ 1->3->8   4 = ④ 3->4->9 */
#ifndef RP_G9_VARIANT
#define RP_G9_VARIANT           1U
#endif
#if (RP_G9_VARIANT < 1U) || (RP_G9_VARIANT > 4U)
#error "RP_G9_VARIANT 只能是 1/2/3/4"
#endif

/* ---------------- 起点模式 ---------------- */
#define RP_START_FULL   0U   /* 全程: 撞线开表, 跑完整路线 */
#define RP_START_SKIP   1U   /* 跳格: 撞线开表, 跳过九宫格整块 */
#define RP_START_GQ     2U   /* 格前: 不从表首起步, 从 OPEN_G9 段直接开表 */
#define RP_START_GH     3U   /* 格后: 从 OPEN_AFTER 段直接开表 */

/* ---------------- 段属性位 ---------------- */
#define SEG_ATTR_NONE        0x00000000u
#define SEG_ATTR_DIAG45      0x00000001u  /* 出盒 45° 灯型判据 */
#define SEG_ATTR_NO_LAMP     0x00000002u  /* 纯里程, 不认灯型 */
#define SEG_ATTR_WAIT_LOST   0x00000004u  /* 必须等真丢线(0 灯) */
#define SEG_ATTR_RUN3_DIAG   0x00000008u  /* 连续 3 灯 -> 45° 转弯 */
#define SEG_ATTR_RUN3_R90    0x00000010u  /* 连续 4 灯 -> 右 90° 转弯 */
#define SEG_ATTR_G9          0x00000020u  /* 九宫格段 */
#define SEG_ATTR_G9_LONG     0x00000040u  /* 九宫格 800mm 共边段(居中保护) */
#define SEG_ATTR_G9_EXIT     0x00000080u  /* 出格段(只认直角灯型) */
#define SEG_ATTR_MASK_LEFT   0x00000100u  /* 虚线干扰在左(非镜像基准) */
#define SEG_ATTR_MASK_RIGHT  0x00000200u  /* 虚线干扰在右(非镜像基准) */
#define SEG_ATTR_EXTRA_ADV   0x00000400u  /* 触发后额外预进 advAddMm */
#define SEG_ATTR_OPEN_G9     0x00000800u  /* 格前起点模式起步段 */
#define SEG_ATTR_OPEN_AFTER  0x00001000u  /* 格后起点模式起步段 */
#define SEG_ATTR_POINT_FB    0x00002000u  /* 里程兜底立即按表角度转 */
#define SEG_ATTR_HI_FIXED    0x00004000u  /* 兜底上限用 hiMm, 不用 len+200 */
#define SEG_ATTR_SKIP_JUMP   0x00008000u  /* 跳格: 本段转完跳到 SKIP_LAND 段 */
#define SEG_ATTR_SKIP_LAND   0x00010000u  /* 跳格: 落点段 */
#define SEG_ATTR_SPRINT      0x00020000u  /* 最后冲刺长直(无兜底) */
#define SEG_ATTR_RUN3_DIAG4  0x00040000u  /* 连续 4 灯 -> 45° 转弯(M 型第 1 边) */
#define SEG_ATTR_MID3        0x00080000u  /* 只认中间三连灯(0x1C/0x38) -> 45° 转弯 */

/* ---------------- 上电默认镜像(build_matrix.py 会临时改写) ---------------- */
#ifndef RP_MIRROR_DEFAULT
#define RP_MIRROR_DEFAULT       0U
#endif

/* 路线段格式 */
typedef struct {
    int32_t  lenMm;     /* 本段直线长度 mm */
    int32_t  turnX10;   /* 段末转角 0.1°, 正 = 右转; 最后一段为 0 */
    uint16_t guardMm;   /* 段末保护长度 mm; 短段(<RP_SHORT_SEG_MM)无保护 */
    float    advAddMm;  /* 触发后额外预进 mm, 叠加在 TurnCtl 基准预进上 */
    uint16_t hiMm;      /* WITH HI_FIXED 时生效: 本段兜底上限 mm */
    uint32_t attr;      /* SEG_ATTR_* 位组合 */
} RouteSeg_t;

/* 当前生效的路线表(由 Init 按走法/起点选定) */
extern const RouteSeg_t *RoutePlan_Route;
extern uint8_t           RoutePlan_RouteLen;

/* ----- 生命周期 ----- */
void     RoutePlan_Init(void);            /* 按配置选表, 恢复运行态 */
void     RoutePlan_Start(void);           /* 开表: 起点模式定位起始段, 记段起点里程 */
void     RoutePlan_Abort(void);           /* 停车复位 */
uint8_t  RoutePlan_Active(void);

/* ----- 段状态查询 ----- */
int32_t  RoutePlan_SegLenMm(void);
int32_t  RoutePlan_SegDoneMm(void);       /* 当前段已走里程 mm */
int32_t  RoutePlan_PeekTurnX10(void);     /* 段末转角(已应用镜像) */
void     RoutePlan_Advance(void);         /* 进入下一段; 跳格段转完直接落到 SKIP_LAND */
uint8_t  RoutePlan_InGuard(void);         /* 1 = 保护段内(不允许触发转弯) */
int32_t  RoutePlan_WindowStartMm(void);   /* 触发窗口起点(段内里程); 整段窗口为 0 */
int32_t  RoutePlan_RemainInWindow(void);  /* 进入窗口后的里程(负 = 尚未进窗口) */
int32_t  RoutePlan_WindowHiMm(void);      /* 兜底上限里程; 九宫格段返回 INT32_MAX */

uint8_t  RoutePlan_GetSegIndex(void);     /* 仅供日志/观测, 控制逻辑请用属性 */
uint8_t  RoutePlan_IsLastSeg(void);
uint8_t  RoutePlan_IsG9Seg(void);
uint8_t  RoutePlan_IsG9LongSeg(void);
uint8_t  RoutePlan_IsG9StartSeg(void);
uint8_t  RoutePlan_IsAfterG9StartSeg(void);

/* ----- 属性查询 ----- */
uint32_t RoutePlan_CurAttr(void);         /* 当前段属性(非起点模式会滤掉对应 OPEN 位) */
uint8_t  RoutePlan_HasAttr(uint32_t bits);
float    RoutePlan_CurAdvAddMm(void);

/* ----- 运行期配置 ----- */
void     RoutePlan_SetMirror(uint8_t mir);
uint8_t  RoutePlan_GetMirror(void);
void     RoutePlan_SetConfig(uint8_t mirror, uint8_t way, uint8_t start); /* way 越界回落默认; 恒 FULL */
void     RoutePlan_SetStart(uint8_t start);
uint8_t  RoutePlan_GetWay(void);
uint8_t  RoutePlan_GetStart(void);

/* 起点撞线预置开关(kz1/kz0) */
void     RoutePlan_SetDashArmed(uint8_t en);
uint8_t  RoutePlan_GetDashArmed(void);

#endif
