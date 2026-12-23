#ifndef __LINEMASKFILTER_H
#define __LINEMASKFILTER_H

#include "stm32f10x.h"

/*
 * 虚线干扰过滤挂件（V2.21, 2026-12-12 定稿 v2）
 *
 * 规则：连通灯型（含单实线/直角弯/全亮全灭）一律放行；
 *       非连通时按本段干扰侧，从内侧找第一个 0，把 0 外侧的灯全清 0。
 *       S1/S8 不参与"找 0"（防极端歪斜时最外侧 0 误当判据）。
 *       镜像开时左右对调，绑 RoutePlan_GetMirror()。
 *
 * LMF_EN=0：完全旁路，等价于没装这个挂件（回退用）。
 */
#ifndef LMF_EN
#define LMF_EN          1U
#endif

/* 干扰侧：0=左侧(SEG23 非镜像)，1=右侧(SEG24/25 非镜像) */
#define LMF_SIDE_LEFT    0U
#define LMF_SIDE_RIGHT   1U

uint8_t LineMaskFilter_Apply(uint8_t mask);

#endif
