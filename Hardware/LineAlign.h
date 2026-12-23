#ifndef __LINEALIGN_H
#define __LINEALIGN_H

/*
 * =====================================================================
 * LineAlign —— 直线循迹(加权误差 + 非线性 PID + 陀螺阻尼 + 进弯限速 + 楔形修正)
 * ---------------------------------------------------------------------
 * 所属层次 : 控制层(横向)
 * 调用节拍 : LineAlign_Update() 每个控制拍(5ms)由主循环调用
 * 输入     : 8 路巡线掩码、陀螺 Z 轴角速度、当前段属性与里程
 * 输出     : Drive_Arc(基速, 转向量); 1~2 灯偏航时的楔形(斜线)修正
 * 关键参数 : 权重 1/2/3/4 · PID KP 2.5 KD 3.5 KNP 0.8 · 基速 52 / 冲刺 85
 * 硬件依赖 : LineSensor, Imu, Drive(经 RoutePlan / SprintProfile 取段信息)
 * =====================================================================
 * 误差定义: 8 灯从左到右权重 -4 -3 -2 -1 +1 +2 +3 +4, 亮灯权重取平均;
 *           误差 > 0 表示线偏右, 转向量 > 0 表示向右修。
 *
 * 处理顺序(Update):
 *   1. 全局灯数门限(亮灯数 0 或 > LA_GATE_LAMP_MAX): 不进 PID, 按保持基速直行,
 *      丢线时用陀螺保持航向; 此分支内所有楔形状态直接退出
 *   2. 计算加权误差 -> 楔形状态机(命中则接管并直接返回)
 *   3. 两灯误差限幅 / 楔形结束后的短暂误差限幅
 *   4. 基速 = 巡航基速 - 误差比例减速, 再经进弯限速与冲刺曲线修正
 *   5. PID: KP*e + KNP*e*|e| + KI*积分 + KD*de
 *   6. 陀螺阻尼: 按角速度反向削减转向量(抑制甩尾/过冲)
 *   7. 转向量限幅(与基速成比例, 下限 LA_STEER_ABS_MIN) + 每拍斜率限制
 */

#include "stm32f10x.h"

/* ----- 速度 ----- */
#ifndef LA_BASE_SPEED
#define LA_BASE_SPEED           52    /* 普通直线巡航基速(百分比) */
#endif
#ifndef LA_SPRINT_BASE_SPEED
#define LA_SPRINT_BASE_SPEED    85    /* 冲刺长直稳定后基速 */
#endif
#ifndef LA_SPRINT_STABLE_MM
#define LA_SPRINT_STABLE_MM     400   /* 冲刺段前 400mm 仍按普通基速 */
#endif
#ifndef LA_SPEED_REF
#define LA_SPEED_REF            60    /* 阻尼/斜率缩放参考速度 */
#endif

/* 进弯限速: 距触发窗口起点 LA_APPROACH_SLOW_MM 内线性降到 LA_APPROACH_SPEED */
#ifndef LA_APPROACH_SLOW_EN
#define LA_APPROACH_SLOW_EN     1
#endif
#ifndef LA_APPROACH_SLOW_MM
#define LA_APPROACH_SLOW_MM     250
#endif
#ifndef LA_APPROACH_SPEED
#define LA_APPROACH_SPEED       36
#endif

/* 丢线陀螺保持航向 */
#ifndef LA_LOST_HS_EN
#define LA_LOST_HS_EN           1
#endif
#ifndef LA_LOST_HS_KP_X10
#define LA_LOST_HS_KP_X10       15
#endif
#ifndef LA_LOST_HS_STEER_MAX
#define LA_LOST_HS_STEER_MAX    6
#endif
#ifndef LA_LOST_HS_REL_PCT
#define LA_LOST_HS_REL_PCT      50
#endif
#ifndef LA_LOST_HS_DB_X10
#define LA_LOST_HS_DB_X10       5
#endif

/* ----- 8 灯权重(中心对称) ----- */
#ifndef LA_W_CENTER
#define LA_W_CENTER             1.0f
#endif
#ifndef LA_W_INNER
#define LA_W_INNER              2.0f
#endif
#ifndef LA_W_MID
#define LA_W_MID                3.0f
#endif
#ifndef LA_W_OUTER
#define LA_W_OUTER              4.0f
#endif
#define LA_ERR_ONE_LAMP         (((LA_W_CENTER) + (LA_W_INNER)) * 0.5f) /* 单内侧灯误差 = 1.5 */

/* ----- PID 与误差 ----- */
#ifndef LA_PID_ERR_RESTORE_EN
#define LA_PID_ERR_RESTORE_EN   0     /* 1 = 对误差做分段线性拉伸后再进 PID */
#endif
#define LA_ERROR_MAX            7.0f
#define LA_KP                   2.5f
#define LA_KI                   0.0f
#define LA_KD                   3.5f
#define LA_KNP                  0.8f  /* 非线性二次项系数 */
#ifndef LA_SLOWDOWN
#define LA_SLOWDOWN             ((int)((LA_BASE_SPEED) * 26 / 100))
#endif
#define LA_INTEGRAL_GATE        3.0f  /* 仅 |误差| < 该值时积分 */
#define LA_INTEGRAL_LIMIT       30.0f
#define LA_SNAP_ERR             1.5f  /* |误差| <= 该值时不限斜率 */

/* 两灯误差限幅(默认关闭) */
#ifndef LA_TWO_LAMP_ERR_CLIP_EN
#define LA_TWO_LAMP_ERR_CLIP_EN  0
#endif
#ifndef LA_TWO_LAMP_ERR_CLIP
#define LA_TWO_LAMP_ERR_CLIP     3.5f
#endif

/* 转向量输出限制 */
#ifndef LA_STEER_SLEW_PER_TICK
#define LA_STEER_SLEW_PER_TICK  10.0f /* 每拍最大变化量(按基速/参考速度缩放) */
#endif
#ifndef LA_STEER_RATIO
#define LA_STEER_RATIO          1.0f
#endif
#ifndef LA_STEER_ABS_MIN
#define LA_STEER_ABS_MIN        15.0f
#endif

/* 宽灯型与全局灯数门限 */
#ifndef LA_WIDE_MASK_COUNT
#define LA_WIDE_MASK_COUNT      4U
#endif
#ifndef LA_GLOBAL_LAMP_GATE
#define LA_GLOBAL_LAMP_GATE     1U
#endif
#ifndef LA_GATE_LAMP_MAX
#define LA_GATE_LAMP_MAX        2U
#endif

/* ----- 陀螺阻尼 ----- */
#ifndef LA_GYRO_DAMP
#define LA_GYRO_DAMP            0.5f
#endif
#ifndef LA_GYRO_DAMP_MAX
#define LA_GYRO_DAMP_MAX        12.0f
#endif
#ifndef LA_RETURN_DAMP_GAIN
#define LA_RETURN_DAMP_GAIN     2.5f  /* 误差回落(误差与微分异号)时的阻尼放大 */
#endif
#ifndef LA_GYRO_DAMP_ERR_SCALE_EN
#define LA_GYRO_DAMP_ERR_SCALE_EN   1
#endif
#ifndef LA_DAMP_ERR_FULL
#define LA_DAMP_ERR_FULL        3.0f
#endif
#ifndef LA_DAMP_ERR_MIN
#define LA_DAMP_ERR_MIN         0.15f
#endif
#ifndef LA_TWO_LAMP_DAMP_EN
#define LA_TWO_LAMP_DAMP_EN     1
#endif
#ifndef LA_TWO_LAMP_DAMP_GAIN
#define LA_TWO_LAMP_DAMP_GAIN   1.0f
#endif

/* ----- 楔形修正(压到 1~2 灯偏航时, 按里程注入一个带陀螺反馈的小转角) ----- */
#ifndef LA_WEDGE_EN
#define LA_WEDGE_EN             1
#endif
#ifndef LA_WEDGE_ERR_TRIG
#define LA_WEDGE_ERR_TRIG       LA_ERR_ONE_LAMP
#endif
#ifndef LA_WEDGE_ERR_MAX
#define LA_WEDGE_ERR_MAX        LA_ERR_ONE_LAMP
#endif
#ifndef LA_WEDGE_ERR_FULL
#define LA_WEDGE_ERR_FULL       LA_ERR_ONE_LAMP
#endif
#ifndef LA_WEDGE_DEG_X10
#define LA_WEDGE_DEG_X10        120   /* 最大修正角度(0.1°) */
#endif
#ifndef LA_WEDGE_RAMP_MM
#define LA_WEDGE_RAMP_MM        20    /* 渐入里程 */
#endif
#ifndef LA_WEDGE_CRUISE_MM
#define LA_WEDGE_CRUISE_MM      80    /* 保持里程 */
#endif
#ifndef LA_WEDGE_BACK_MM
#define LA_WEDGE_BACK_MM        30    /* 渐出里程 */
#endif
#ifndef LA_WEDGE_HEAD_KP
#define LA_WEDGE_HEAD_KP        220   /* 航向误差 -> 差速增益 x100 */
#endif
#ifndef LA_WEDGE_RATE_KD
#define LA_WEDGE_RATE_KD        5     /* 角速度 -> 差速增益 x100 */
#endif
#ifndef LA_WEDGE_STEER_MAX
#define LA_WEDGE_STEER_MAX      11
#endif
#ifndef LA_WEDGE_BASE_SPEED
#define LA_WEDGE_BASE_SPEED     35
#endif
#ifndef LA_WEDGE_TIMEOUT_MS
#define LA_WEDGE_TIMEOUT_MS     3200U
#endif
#ifndef LA_WEDGE_CTRL_LOST_MS
#define LA_WEDGE_CTRL_LOST_MS   40U   /* 两拍之间超过该值判定控制中断 */
#endif
#ifndef LA_WEDGE_SEG_BACK_MM
#define LA_WEDGE_SEG_BACK_MM    20U   /* 段内里程回退超过该值退出 */
#endif
#ifndef LA_WEDGE_POST_MS
#define LA_WEDGE_POST_MS        267U  /* 退出后的误差限幅冷却时长 */
#endif
#ifndef LA_WEDGE_POST_ERR_CLIP
#define LA_WEDGE_POST_ERR_CLIP  LA_W_CENTER
#endif

#define LA_WEDGE_IDLE           0U
#define LA_WEDGE_RAMP_IN        1U
#define LA_WEDGE_CRUISE         2U
#define LA_WEDGE_BACK           3U

/* 楔形退出原因 */
#define LA_WX_NONE              0U
#define LA_WX_LAMP              1U
#define LA_WX_IMU               2U
#define LA_WX_TIMEOUT           3U
#define LA_WX_CROSS             4U  /* 车身已摆过中心 */
#define LA_WX_DIST              5U
#define LA_WX_CTRL              6U
#define LA_WX_SEG               7U

void     LineAlign_Init(void);
void     LineAlign_Reset(void);
void     LineAlign_Update(uint8_t mask);
int8_t   LineAlign_GetError(void);
int16_t  LineAlign_GetSteerX10(void);       /* 转向量 x10 */
int16_t  LineAlign_GetBaseSpeed(void);
int16_t  LineAlign_GetClipLimitX10(void);

/* 楔形状态观测(供日志) */
int16_t  LineAlign_GetWedgePhase(void);
int16_t  LineAlign_GetWedgeCruiseMm(void);
int16_t  LineAlign_GetWedgeOffX10(void);
int16_t  LineAlign_GetWedgeTargetDX10(void);
int16_t  LineAlign_GetWedgeExitReason(void);
int32_t  LineAlign_GetWedgeBaseYawX10(void);
int32_t  LineAlign_GetWedgeDYawX10(void);
int32_t  LineAlign_GetWedgeGyroRaw(void);

#endif
