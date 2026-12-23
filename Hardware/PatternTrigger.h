#ifndef __PATTERNTRIGGER_H
#define __PATTERNTRIGGER_H

/*
 * =====================================================================
 * PatternTrigger —— 灯型识别与触发判定(含发车直线冲线逻辑)
 * ---------------------------------------------------------------------
 * 所属层次 : 感知/决策
 * 调用节拍 : PatternTrigger_Update() 每个控制拍调用; StartLineTick() 发车阶段调用
 * 输入     : 8 路巡线掩码(bit0..7 = 左到右或按 LineSensor 约定)、当前段属性
 * 输出     : 触发类型 TRIG_*; 发车阶段直接驱动 Drive 并启动路线
 * 关键参数 : 确认帧数 4(普通) / 7(九宫格内部) · 发车 PWM/斜坡/超时/冲线距离
 * 硬件依赖 : LineSensor / Drive / Imu(发车直线航向保持)
 * =====================================================================
 * 触发类型:
 *   TRIG_NONE     未命中
 *   TRIG_RIGHT90  直角(右 90°)
 *   TRIG_OTHER    丢线/无法分类(兜底按表角度转)
 *   TRIG_DIAG45   45° 斜线(出盒 / M 型 / 切角)
 *   TRIG_POINT    点触发(仅属性读取方使用)
 *   TRIG_TRAPEZOID 梯形/全黑(九宫格常见路口)
 *
 * 灯型需要连续 need 帧保持同一类型才输出触发, 防单帧抖动误触发。
 */

#include "stm32f10x.h"

#define TRIG_NONE       0U
#define TRIG_RIGHT90    1U
#define TRIG_OTHER      2U
#define TRIG_DIAG45     3U
#define TRIG_POINT      4U
#define TRIG_TRAPEZOID  5U

/* 45° 灯型判据: 掩码等于 DIAG45_MASK 或 0x0C; ALLOW_3LAMP=1 时任意 3 灯也算 */
#ifndef DIAG45_MASK
#define DIAG45_MASK         0x30U
#endif
#ifndef DIAG45_ALLOW_3LAMP
#define DIAG45_ALLOW_3LAMP  1U
#endif

/* 连续确认帧数 */
#ifndef TG_HOLD_FRAMES
#define TG_HOLD_FRAMES      4U
#endif
#ifndef TG_HOLD_FRAMES_G9
#define TG_HOLD_FRAMES_G9   7U
#endif

/* ----- 发车直线(踩白线冲终点线)参数 ----- */
#ifndef START_PWM
#define START_PWM           15    /* 起步 PWM */
#endif
#ifndef START_RAMP_PWM
#define START_RAMP_PWM      36    /* 斜坡结束后的直线 PWM */
#endif
#ifndef START_RAMP_MS
#define START_RAMP_MS       400U  /* 斜坡时长(ms), 0 = 不斜坡 */
#endif
#ifndef START_CROSS_MM
#define START_CROSS_MM      100U  /* 撞线后继续前进的里程(mm)才算过线 */
#endif
#ifndef START_CROSS_TIMEOUT_MS
#define START_CROSS_TIMEOUT_MS 2000U /* 撞线后最久等待(ms) */
#endif
#ifndef START_TIMEOUT_MS
#define START_TIMEOUT_MS    12000U   /* 发车直线总超时(ms), 超时也开表 */
#endif

/* 发车直线航向保持(用陀螺仪把车身拉回出发航向) */
#ifndef DASH_HS_EN
#define DASH_HS_EN          1
#endif
#ifndef DASH_HS_KP_X10
#define DASH_HS_KP_X10      15    /* 航向误差(0.1°) -> 差速, 增益 x10 */
#endif
#ifndef DASH_HS_STEER_MAX
#define DASH_HS_STEER_MAX   6     /* 最大修正量(PWM) */
#endif
#ifndef DASH_HS_REL_PCT
#define DASH_HS_REL_PCT     50    /* 修正量上限占当前 PWM 的百分比 */
#endif
#ifndef DASH_HS_DB_X10
#define DASH_HS_DB_X10      5     /* 航向死区(0.1°) */
#endif

/* 右轮偏置(相对 START_RAMP_PWM 的占空比差, 正 = 右轮减速) */
#ifndef DASH_R_BIAS
#define DASH_R_BIAS         0
#endif

void     PatternTrigger_Init(void);
void     PatternTrigger_Reset(void);
uint8_t  PatternTrigger_Update(uint8_t mask, int32_t nextTurnX10); /* 返回 TRIG_*; nextTurnX10 保留未用 */
uint8_t  PatternTrigger_GetType(void);
uint8_t  PatternTrigger_GetHold(void);

/* 发车直线: 返回 1 继续发车直线, 0 表示已过线/超时并已启动路线 */
uint8_t  PatternTrigger_StartLineTick(uint8_t mask);

void     PatternTrigger_SetArmed(uint8_t en);   /* 0 时停车并撤防 */
uint8_t  PatternTrigger_GetArmed(void);
uint8_t  PatternTrigger_GetDashPhase(void);     /* 0 未布防, 1 已布防, 2 直线中, 3 已撞线 */

#endif
