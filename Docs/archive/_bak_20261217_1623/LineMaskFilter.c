/*
 * LineMaskFilter.c —— 虚线干扰过滤挂件（定稿 v2）
 * 判据：亮灯是否连成一片。连通放行；非连通按干扰侧找 0 边界清外侧。
 * 唯一依赖：RoutePlan_CurAttr() / RoutePlan_GetMirror()
 * 纯函数、不读传感器、不写电机、不持状态。
 */
#include "LineMaskFilter.h"
#include "RoutePlan.h"
#include "LineSensor.h"   /* LINE_SENSOR_MASK / LINE_SENSOR_TOP_BIT */

/* 亮灯是否连成一片：0 灯 / 1 灯 / 多灯但中间无断开 -> 1 */
static uint8_t LMF_IsContinuous(uint8_t m)
{
    uint8_t i;
    uint8_t first = 8U;   /* 8 = 无亮灯 */
    uint8_t last  = 0U;
    uint8_t n     = 0U;

    for (i = 0U; i < 8U; i++) {
        if ((m & (uint8_t)(1U << i)) != 0U) {
            if (n == 0U) { first = i; }
            last = i;
            n++;
        }
    }
    if (n <= 1U) { return 1U; }                          /* 0/1 灯 = 连通 */
    if ((uint8_t)(last - first + 1U) == n) { return 1U; } /* 中间无断开 */
    return 0U;                                           /* 分成两段以上 */
}

/* 左侧干扰：从 S2(bit1) 向右找第一个 0，清它左边全部（含 S1）*/
static uint8_t LMF_ClearLeftSide(uint8_t m)
{
    uint8_t i;
    for (i = 1U; i < 8U; i++) {              /* S1(bit0) 不参与找 0 */
        if ((m & (uint8_t)(1U << i)) == 0U) {
            uint8_t clr = (uint8_t)((1U << i) - 1U);     /* bit0..bit(i-1) */
            m &= (uint8_t)~clr;
            break;
        }
    }
    return m;
}

/* 右侧干扰：从最右第二路 向左找第一个 0，清它右边全部（含最右路）*/
static uint8_t LMF_ClearRightSide(uint8_t m)
{
    int8_t i;
    for (i = (int8_t)(LINE_SENSOR_TOP_BIT - 1); i >= 0; i--) {   /* 最右路不参与找 0 */
        if ((m & (uint8_t)(1U << i)) == 0U) {
            uint8_t clr = (uint8_t)(LINE_SENSOR_MASK & ~((1U << (i + 1)) - 1U));  /* bit(i+1)..最右位 */
            m &= (uint8_t)~clr;
            break;
        }
    }
    return m;
}

uint8_t LineMaskFilter_Apply(uint8_t mask)
{
#if (LMF_EN != 0U)
    uint32_t attr = RoutePlan_CurAttr();
    uint8_t  mir  = RoutePlan_GetMirror();
    uint8_t  side;

    /* 本段是否有预设干扰侧(V3: 读表里的属性位, 不再写死段号) */
    if ((attr & SEG_ATTR_MASK_LEFT) != 0U) {
        side = (mir != 0U) ? LMF_SIDE_RIGHT : LMF_SIDE_LEFT;
    } else if ((attr & SEG_ATTR_MASK_RIGHT) != 0U) {
        side = (mir != 0U) ? LMF_SIDE_LEFT : LMF_SIDE_RIGHT;
    } else {
        return mask;                          /* 其他段完全不处理 */
    }

    /* 连通灯型（含单实线/直角弯/全亮全灭）一律放行 */
    if (LMF_IsContinuous(mask) != 0U) {
        return mask;
    }

    /* 非连通：按干扰侧找 0 边界清外侧 */
    if (side == LMF_SIDE_LEFT) {
        mask = LMF_ClearLeftSide(mask);
    } else {
        mask = LMF_ClearRightSide(mask);
    }
#endif
    return mask;
}
