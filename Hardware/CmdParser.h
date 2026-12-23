#ifndef __CMDPARSER_H
#define __CMDPARSER_H

/*
 * =====================================================================
 * CmdParser —— 串口(蓝牙)命令解析与执行
 * ---------------------------------------------------------------------
 * 所属层次 : 交互层
 * 调用节拍 : 主循环每次空转调用 CmdParser_Update(); 行结束符(\r 或 \n)触发执行
 * 输入     : Serial 接收字节流, 行最大 CMD_LINE_MAX-1 字符
 * 输出     : 模式/配置修改、台架点动、传感器/编码器/里程查询文本
 * 关键参数 : CMD_LINE_MAX 24
 * 硬件依赖 : Serial(USART3)
 * =====================================================================
 * 命令只在停车态(PA0 停止)生效的: 模式切换 r/l/tg/gq/gh、台架 xb、xcz、xc、
 * 线色切换 H/B。tn 为直接测试转弯(需陀螺在线且空闲)。
 * 完整命令表见 Docs/命令协议.md。
 */

#include <stdint.h>

#define CMD_LINE_MAX    24U

/* 由 main.c 提供: 1 = 正在行驶 */
uint8_t Main_IsRunning(void);

void    CmdParser_Init(void);

/* 台架模式: 命令直接写电机, 主循环据此暂停 Drive_Stop() */
uint8_t Cmd_BenchActive(void);
void    Cmd_BenchCancel(void);

void    CmdParser_Update(void);

#endif
