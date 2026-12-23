/**
  ******************************************************************************
  * @file    CmdParser.h
  * @brief   V2 串口运行时命令解析
  *
  * 支持的命令（V2 四模块重构）：
  *   k           打印路线表状态
  *   ke1 / ke0   使能 / 关闭（预留）
  *   kz1 / kz0   起点撞线预置开 / 关
  *   km1 / km0   镜像赛道开 / 关
  *   tn<角度>    单独测试转弯（如 tn900 = 右转 90°）
  *   sp1 / sp0   加减速开关（预留，默认关）
  *   R           打印当前路线段与进度
  *   m           记录模式打标记点
  *   xb<L>,<R>   [台架, 仅停车态] 直给左右轮百分比 -100..100, 如 xb30,30
  *   x0          [台架] 停车并退出直控
  *   xe          [台架] 打印两路编码器 raw/delta/total/glitch/inv
  *   xs          [台架] 打印 S1..S8 逐路原始 OUT 电平 + 极性 + 掩码
  ******************************************************************************
  */

#ifndef __CMDPARSER_H
#define __CMDPARSER_H

#include <stdint.h>

#define CMD_LINE_MAX    24U     /* 一条命令的最大字节数（防溢出） */

/* V4: 命令安全门 —— 主循环提供"是否循迹中"状态, 跑动中拒绝切模式 */
uint8_t Main_IsRunning(void);

void CmdParser_Init(void);

/*
 * TB6612 台架直控状态 (停车态 xb/x0 命令, 不参与比赛逻辑)。
 * Cmd_BenchActive(): 非 0 表示 xb 正在直接驱动电机, main 待机分支不要
 *                    调 Drive_Stop() 覆盖它。
 * Cmd_BenchCancel(): 退出直控、停电机、恢复速度环默认状态; 发车入口必调。
 */
uint8_t Cmd_BenchActive(void);
void    Cmd_BenchCancel(void);

/*
 * 每 5ms 主循环调一次。
 * 内部会从 Serial 取走所有已到达的字节并逐字节解析，
 * 解析出完整命令后立刻执行。
 */
void CmdParser_Update(void);

#endif /* __CMDPARSER_H */
