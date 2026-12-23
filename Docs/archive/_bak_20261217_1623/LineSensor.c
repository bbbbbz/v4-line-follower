#include "LineSensor.h"
#include "Tick.h"

/*
 * 灰度巡线传感器驱动 —— YB-MVX05 八路分时复用模块
 * =====================================================================
 * 固定约定：
 *   - 上层看到的掩码永远是"压线位=1"；
 *   - 极性换算只在本文件做一次（LINE_ACTIVE_LEVEL）；
 *   - 一致性滤波作用于整帧掩码；
 *   - 返回值一律 & LINE_SENSOR_MASK。
 */

/* ==================== 1. 引脚定义 ==================== */

/*
 * 地址线分属两个端口，OUT 单独一组宏：
 *   AD0 -> PB0    AD1 -> PB1    AD2 -> PA4    OUT -> PA5
 */
#define LINE_AD_GPIO        GPIOB
#define LINE_AD_GPIO_CLK    RCC_APB2Periph_GPIOB

#define LINE_AD2_GPIO       GPIOA
#define LINE_AD2_GPIO_CLK   RCC_APB2Periph_GPIOA

#define LINE_OUT_GPIO       GPIOA
#define LINE_OUT_GPIO_CLK   RCC_APB2Periph_GPIOA

#define LINE_AD0_PIN        GPIO_Pin_0      /* PB0 */
#define LINE_AD1_PIN        GPIO_Pin_1      /* PB1 */
#define LINE_AD2_PIN        GPIO_Pin_4      /* PA4 */
#define LINE_AD_PINS        ((uint16_t)(LINE_AD0_PIN | LINE_AD1_PIN))
#define LINE_OUT_PIN        GPIO_Pin_5      /* PA5（避开 PA12 的 USB 1.5k 上拉） */

static const uint8_t LINE_CH_ADDR[LINE_SENSOR_COUNT] = {
    LINE_CH_ADDR_LIST
};

/* ==================== 2. 采样 ==================== */

/* 写 3 位地址到 AD2/AD1/AD0（推挽输出，BSRR 原子置位/复位） */
static void LineSensor_SelectAddr(uint8_t addr)
{
    if ((addr & 0x01U) != 0U) {
        GPIO_SetBits(LINE_AD_GPIO, LINE_AD0_PIN);
    } else {
        GPIO_ResetBits(LINE_AD_GPIO, LINE_AD0_PIN);
    }

    if ((addr & 0x02U) != 0U) {
        GPIO_SetBits(LINE_AD_GPIO, LINE_AD1_PIN);
    } else {
        GPIO_ResetBits(LINE_AD_GPIO, LINE_AD1_PIN);
    }

    if ((addr & 0x04U) != 0U) {
        GPIO_SetBits(LINE_AD2_GPIO, LINE_AD2_PIN);
    } else {
        GPIO_ResetBits(LINE_AD2_GPIO, LINE_AD2_PIN);
    }
}

/* 读 OUT 原始电平并按极性折算成"是否压线"（返回 1 = 该通道压线） */
static uint8_t LineSensor_ReadOutActive(void)
{
    uint8_t level = (GPIO_ReadInputDataBit(LINE_OUT_GPIO, LINE_OUT_PIN) != 0U) ? 1U : 0U;

#if (LINE_ACTIVE_LEVEL == 1)
    return level;
#else
    return (level == 0U) ? 1U : 0U;
#endif
}

/*
 * 采样：写地址 -> 等稳定 -> 读 OUT，逐通道扫 8 次拼成一帧。
 * 顺序不能反，否则整帧会错位一格。
 */
static uint8_t LineSensor_SampleRaw(void)
{
    uint8_t  value = 0U;
    uint8_t  ch;

    for (ch = 0U; ch < (uint8_t)LINE_SENSOR_COUNT; ch++) {
        LineSensor_SelectAddr(LINE_CH_ADDR[ch]);
        Tick_DelayUs(LINE_MUX_SETTLE_US);
        if (LineSensor_ReadOutActive() != 0U) {
            value = (uint8_t)(value | (uint8_t)(1U << ch));
        }
    }

    return (uint8_t)(value & LINE_SENSOR_MASK);
}

uint8_t LineSensor_ReadAllRaw(void)
{
    return LineSensor_SampleRaw();
}

void LineSensor_DumpRawLevels(uint8_t *lv)
{
    uint8_t ch;

    for (ch = 0U; ch < (uint8_t)LINE_SENSOR_COUNT; ch++) {
        LineSensor_SelectAddr(LINE_CH_ADDR[ch]);
        Tick_DelayUs(LINE_MUX_SETTLE_US);
        lv[ch] = (GPIO_ReadInputDataBit(LINE_OUT_GPIO, LINE_OUT_PIN) != 0U) ? 1U : 0U;
    }
}

void LineSensor_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;

    RCC_APB2PeriphClockCmd(LINE_AD_GPIO_CLK | LINE_AD2_GPIO_CLK | LINE_OUT_GPIO_CLK, ENABLE);

    /* AD0/AD1 = 推挽输出（GPIOB） */
    GPIO_InitStructure.GPIO_Pin   = LINE_AD_PINS;
    GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_Out_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(LINE_AD_GPIO, &GPIO_InitStructure);
    GPIO_ResetBits(LINE_AD_GPIO, LINE_AD_PINS);

    /* AD2 = 推挽输出（PA4） */
    GPIO_InitStructure.GPIO_Pin   = LINE_AD2_PIN;
    GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_Out_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(LINE_AD2_GPIO, &GPIO_InitStructure);
    GPIO_ResetBits(LINE_AD2_GPIO, LINE_AD2_PIN);

    /*
     * OUT = 浮空输入（PA5）。
     * 不用内部上拉：上拉会把模块输出的低电平抬高，缩小噪声余量；
     * 模块输出为推挽数字电平，直接驱动 PA5 更干净。
     */
    GPIO_InitStructure.GPIO_Pin   = LINE_OUT_PIN;
    GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_IN_FLOATING;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(LINE_OUT_GPIO, &GPIO_InitStructure);

    LineSensor_ResetFilter();
}

/* ==================== 3. 滤波读取 ==================== */

static uint8_t s_filtered   = 0U;   /* 滤波后的稳定值，上层看到的就是它 */
static uint8_t s_pending    = 0U;   /* 正在确认中的新值 */
static uint8_t s_pendingCnt = 0U;   /* 该新值已连续出现的次数 */

uint8_t LineSensor_ReadAll(void)
{
    uint8_t sample = LineSensor_SampleRaw();

#if (LINE_FILTER_SAMPLES <= 1)
    s_filtered   = sample;
    s_pending    = sample;
    s_pendingCnt = 0U;
#else
    if (sample == s_filtered) {
        /* 与稳定值一致：之前的"变化"是毛刺，待确认值作废 */
        s_pendingCnt = 0U;
    } else if (sample == s_pending) {
        /* 新值持续出现：累计次数，达到门限才承认 */
        if (s_pendingCnt < 0xFFU) {
            s_pendingCnt++;
        }
        if (s_pendingCnt >= (uint8_t)LINE_FILTER_SAMPLES) {
            s_filtered   = s_pending;
            s_pendingCnt = 0U;
        }
    } else {
        /* 又出现不同的新值：重新开始计数（首次出现记为 1） */
        s_pending    = sample;
        s_pendingCnt = 1U;
    }
#endif

    return s_filtered;
}

void LineSensor_ResetFilter(void)
{
    s_filtered   = LineSensor_SampleRaw();
    s_pending    = s_filtered;
    s_pendingCnt = 0U;
}

uint8_t LineSensor_Read(uint8_t ch)
{
    if (ch >= (uint8_t)LINE_SENSOR_COUNT) {
        return 0U;
    }
    return (uint8_t)((s_filtered >> ch) & 0x01U);
}

/* ==================== 4. 判定辅助（纯函数） ==================== */

uint8_t LineSensor_IsAllWhite(uint8_t sensorMask)
{
    return ((sensorMask & LINE_SENSOR_MASK) == 0x00U) ? 1U : 0U;
}

uint8_t LineSensor_IsAllBlack(uint8_t sensorMask)
{
    return ((sensorMask & LINE_SENSOR_MASK) == LINE_SENSOR_MASK) ? 1U : 0U;
}

uint8_t LineSensor_CountActive(uint8_t sensorMask)
{
    uint8_t count = 0U;
    uint8_t bits  = (uint8_t)(sensorMask & LINE_SENSOR_MASK);

    while (bits != 0U) {
        if ((bits & 0x01U) != 0U) {
            count++;
        }
        bits = (uint8_t)(bits >> 1);
    }
    return count;
}

uint8_t LineSensor_GetLeftEdge(uint8_t sensorMask)
{
    uint8_t bits = (uint8_t)(sensorMask & LINE_SENSOR_MASK);
    uint8_t ch;

    for (ch = 0U; ch < (uint8_t)LINE_SENSOR_COUNT; ch++) {
        if ((bits & (uint8_t)(1U << ch)) != 0U) {
            return ch;
        }
    }
    return LINE_EDGE_NONE;
}

uint8_t LineSensor_GetRightEdge(uint8_t sensorMask)
{
    uint8_t bits = (uint8_t)(sensorMask & LINE_SENSOR_MASK);
    uint8_t ch;

    for (ch = (uint8_t)LINE_SENSOR_COUNT; ch > 0U; ch--) {
        uint8_t idx = (uint8_t)(ch - 1U);
        if ((bits & (uint8_t)(1U << idx)) != 0U) {
            return idx;
        }
    }
    return LINE_EDGE_NONE;
}
