#ifndef __RACELOG_H
#define __RACELOG_H

#include "stm32f10x.h"

/*
 * =====================================================================
 * RaceLog —— M5 日志（V2 四模块重构）
 * 由 main.c (V1) 的状态行抽出。
 * =====================================================================
 *
 * 状态行（5ms 快环沿用现有配置）：
 *   S1-S8=<mask> n=<灯数> err=<偏差> steer=<舵量> yaw=<0.1度> d=<总里程>
 *   seg=<段号> sd=<段内已走> sl=<段长> mode=<GUARD/WIN/TURN/START>
 *   owns=<RP/LA/TG/TC> trig=<0无/1直角/2其他> hold=<确认帧> turn=<目标角> rem=<剩余角>
 *   base=72 dl=<> dr=<> flt=<兜底码>
 *
 * 日志增强（2026-12-09，对标 V1 logdbg，全部观测性质）：
 *   t=<毫秒,上电起算> ctl=<真正写电机的分支,见 Drive.h DRV_SRC_*>
 *   tcst=<TurnCtl状态 1加速/2减速/3爬行/4刹车> wd=<期望角速x10> wa=<实际角速x10>
 *   fine=<残差补位次数0~2>  —— 这次 45° 卡壳就是看 tcst=3 + wd=450 但 wa=60 定位的
 *   owns= 是"仲裁器授权谁控", ctl= 是"实际谁把PWM写进电机"，分叉处两者不同。
 * =====================================================================
 */

/* owns 字段取值 */
#define OWN_RP      0U   /* RoutePlan 路线表 */
#define OWN_LA      1U   /* LineAlign 纠偏 */
#define OWN_TG      2U   /* PatternTrigger 触发(起点撞线) */
#define OWN_TC      3U   /* TurnCtl 转弯 */

/* mode 字段取值 */
#define MODE_START   0U
#define MODE_GUARD   1U
#define MODE_WIN     2U
#define MODE_TURN    3U

/* ---------------- API ---------------- */
void RaceLog_Init(void);

/*
 * 打印一行状态。参数由仲裁器传入，其余字段内部读各模块 getter。
 *   mask   本拍传感器掩码
 *   owns   本拍谁控制电机（OWN_*）
 *   mode   当前模式（MODE_*）
 *   flt    兜底码（0=无）
 */
void RaceLog_Line(uint8_t mask, uint8_t owns, uint8_t mode, uint8_t flt);

/* 事件行 */
void RaceLog_Event(const char *s);

/* 发车时打一次：本版实际生效的开关 / 字段图例 / 零点 */
void RaceLog_Config(void);
void RaceLog_Legend(void);
void RaceLog_Start(void);

#endif /* __RACELOG_H */
