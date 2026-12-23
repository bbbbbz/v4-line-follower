#ifndef __LINEMASKFILTER_H
#define __LINEMASKFILTER_H

/*
 * =====================================================================
 * LineMaskFilter —— 虚线干扰过滤
 * ---------------------------------------------------------------------
 * 所属层次 : 感知预处理
 * 调用节拍 : 5ms (LineSensor_ReadAll 之后, 仲裁之前)
 * 输入     : 8 路原始掩码 (bit0=S1 .. bit7=S8)
 * 输出     : 去掉虚线侧干扰灯后的掩码
 * 关键参数 : LMF_EN=1; 只对带 MASK_LEFT/RIGHT 属性的段生效
 * 硬件依赖 : 无 (纯算法)
 * =====================================================================
 */

#include "stm32f10x.h"

#ifndef LMF_EN
#define LMF_EN          1U
#endif

#define LMF_SIDE_LEFT    0U
#define LMF_SIDE_RIGHT   1U

uint8_t LineMaskFilter_Apply(uint8_t mask);

#endif
