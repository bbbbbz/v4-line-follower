#ifndef __RACELOG_H
#define __RACELOG_H

/*
 * =====================================================================
 * RaceLog —— 串口观测日志(周期状态行 / 事件 / 配置 / 图例)
 * ---------------------------------------------------------------------
 * 所属层次 : 调试观测
 * 调用节拍 : RaceLog_Line() 每 ROBOT_REPORT_PERIOD_MS(50ms) 一次; 其余按事件调用
 * 输入     : 各模块状态查询接口
 * 输出     : Serial 文本行(字段顺序固定, 上位机解析脚本依赖, 请勿改动)
 * 关键参数 : 无
 * 硬件依赖 : Serial(USART3)
 * =====================================================================
 */

#include "stm32f10x.h"

/* 电机所有权(仲裁结果) */
#define OWN_RP      0U   /* 路线表接管(发车/等待) */
#define OWN_LA      1U   /* 直线循迹(保护段/触发窗口) */
#define OWN_TG      2U   /* 发车直线 */
#define OWN_TC      3U   /* 转弯/预进 */

/* 当前运行模式 */
#define MODE_START   0U
#define MODE_GUARD   1U
#define MODE_WIN     2U
#define MODE_TURN    3U

void RaceLog_Init(void);
void RaceLog_Line(uint8_t mask, uint8_t owns, uint8_t mode, uint8_t flt); /* 周期状态行 */
void RaceLog_Event(const char *s);     /* 事件行: ">> 文本" */
void RaceLog_Config(void);             /* 开机打印当前关键编译期参数 */
void RaceLog_Legend(void);             /* 开机打印字段图例 */
void RaceLog_Start(void);              /* 发车时刻行 */

#endif
