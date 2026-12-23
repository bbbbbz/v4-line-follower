/*
 * =====================================================================
 * LineMaskFilter.c —— 虚线干扰过滤
 * ---------------------------------------------------------------------
 * 所属层次 : 感知预处理
 * 调用节拍 : 5ms (LineSensor_ReadAll 之后, 仲裁之前)
 * 输入     : 8 路原始掩码 + 当前段 MASK_LEFT/MASK_RIGHT 属性 + 镜像标志
 * 输出     : 去掉虚线侧干扰灯后的掩码; 连续灯型原样放行
 * 关键参数 : 仅对带 MASK_LEFT/MASK_RIGHT 的段生效
 * 硬件依赖 : 无
 * =====================================================================
 */

#include "LineMaskFilter.h"
#include "RoutePlan.h"
#include "LineSensor.h"

/* 亮灯是否连续 (允许单个灯); 连续说明是真实线型, 不做裁剪 */
static uint8_t LMF_IsContinuous(uint8_t m)
{
    uint8_t i;
    uint8_t first = 8U;
    uint8_t last  = 0U;
    uint8_t n     = 0U;

    for (i = 0U; i < 8U; i++) {
        if ((m & (uint8_t)(1U << i)) != 0U) {
            if (n == 0U) { first = i; }
            last = i;
            n++;
        }
    }
    if (n <= 1U) { return 1U; }
    if ((uint8_t)(last - first + 1U) == n) { return 1U; }
    return 0U;
}

/* 保留从 S1(bit0) 起连续亮的一簇, 清掉右侧孤立灯 (左侧干扰) */
static uint8_t LMF_ClearLeftSide(uint8_t m)
{
    uint8_t i;
    for (i = 1U; i < 8U; i++) {
        if ((m & (uint8_t)(1U << i)) == 0U) {
            uint8_t clr = (uint8_t)((1U << i) - 1U);
            m &= (uint8_t)~clr;
            break;
        }
    }
    return m;
}

/* 保留从 S8(bit7) 起连续亮的一簇, 清掉左侧孤立灯 (右侧干扰) */
static uint8_t LMF_ClearRightSide(uint8_t m)
{
    int8_t i;
    for (i = (int8_t)(LINE_SENSOR_TOP_BIT - 1); i >= 0; i--) {
        if ((m & (uint8_t)(1U << i)) == 0U) {
            uint8_t clr = (uint8_t)(LINE_SENSOR_MASK & ~((1U << (i + 1)) - 1U));
            m &= (uint8_t)~clr;
            break;
        }
    }
    return m;
}

/*
 * 按当前段属性裁剪虚线侧干扰灯。
 * 前置: 当前路线段已激活; 镜像时左右属性取反。
 * 无副作用, 返回过滤后的掩码。
 */
uint8_t LineMaskFilter_Apply(uint8_t mask)
{
#if (LMF_EN != 0U)
    uint32_t attr = RoutePlan_CurAttr();
    uint8_t  mir  = RoutePlan_GetMirror();
    uint8_t  side;

    if ((attr & SEG_ATTR_MASK_LEFT) != 0U) {
        side = (mir != 0U) ? LMF_SIDE_RIGHT : LMF_SIDE_LEFT;
    } else if ((attr & SEG_ATTR_MASK_RIGHT) != 0U) {
        side = (mir != 0U) ? LMF_SIDE_LEFT : LMF_SIDE_RIGHT;
    } else {
        return mask;
    }

    /* 真实连续线型不裁剪 */
    if (LMF_IsContinuous(mask) != 0U) {
        return mask;
    }

    if (side == LMF_SIDE_LEFT) {
        mask = LMF_ClearLeftSide(mask);
    } else {
        mask = LMF_ClearRightSide(mask);
    }
#endif
    return mask;
}
