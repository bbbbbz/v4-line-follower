/*
 * =====================================================================
 * LineSensor.c —— 8 路循迹传感器驱动
 * ---------------------------------------------------------------------
 * 所属层次 : 感知
 * 调用节拍 : 5ms (主控制拍)
 * 输入     : AD0/AD1/AD2 选通地址 -> OUT 数字电平
 * 输出     : bit0=S1 .. bit7=S8 的 8 位压线掩码
 * 关键参数 : 2 帧一致滤波 · 选通稳定 50us · 默认白线 active=0
 * 硬件依赖 : AD0=PB0 · AD1=PB1 · AD2=PA4 · OUT=PA5 (浮空输入)
 * =====================================================================
 */

#include "LineSensor.h"
#include "Tick.h"

#define LINE_AD_GPIO        GPIOB
#define LINE_AD_GPIO_CLK    RCC_APB2Periph_GPIOB

#define LINE_AD2_GPIO       GPIOA
#define LINE_AD2_GPIO_CLK   RCC_APB2Periph_GPIOA

#define LINE_OUT_GPIO       GPIOA
#define LINE_OUT_GPIO_CLK   RCC_APB2Periph_GPIOA

#define LINE_AD0_PIN        GPIO_Pin_0
#define LINE_AD1_PIN        GPIO_Pin_1
#define LINE_AD2_PIN        GPIO_Pin_4
#define LINE_AD_PINS        ((uint16_t)(LINE_AD0_PIN | LINE_AD1_PIN))
#define LINE_OUT_PIN        GPIO_Pin_5

static const uint8_t LINE_CH_ADDR[LINE_SENSOR_COUNT] = {
    LINE_CH_ADDR_LIST
};

static uint8_t s_activeLevel = (uint8_t)LINE_ACTIVE_LEVEL;

/* 输出 3 位通道地址 (AD0=PB0, AD1=PB1, AD2=PA4) */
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

/* 读 OUT 并按 activeLevel 换算成"是否压线" */
static uint8_t LineSensor_ReadOutActive(void)
{
    uint8_t level = (GPIO_ReadInputDataBit(LINE_OUT_GPIO, LINE_OUT_PIN) != 0U) ? 1U : 0U;
    return (level == s_activeLevel) ? 1U : 0U;
}

/* 轮询 8 个通道, 拼成一帧原始掩码 (耗时 8*50us ≈ 400us) */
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

/*
 * 配置选通脚(推挽输出)与 OUT 脚(浮空输入), 并做一次滤波初始化。
 * 前置: 需在 Tick_Init/GPIO 时钟可用之后调用。
 */
void LineSensor_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;

    RCC_APB2PeriphClockCmd(LINE_AD_GPIO_CLK | LINE_AD2_GPIO_CLK | LINE_OUT_GPIO_CLK, ENABLE);

    GPIO_InitStructure.GPIO_Pin   = LINE_AD_PINS;
    GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_Out_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(LINE_AD_GPIO, &GPIO_InitStructure);
    GPIO_ResetBits(LINE_AD_GPIO, LINE_AD_PINS);

    GPIO_InitStructure.GPIO_Pin   = LINE_AD2_PIN;
    GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_Out_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(LINE_AD2_GPIO, &GPIO_InitStructure);
    GPIO_ResetBits(LINE_AD2_GPIO, LINE_AD2_PIN);

    GPIO_InitStructure.GPIO_Pin   = LINE_OUT_PIN;
    GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_IN_FLOATING;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(LINE_OUT_GPIO, &GPIO_InitStructure);

    LineSensor_ResetFilter();
}

void LineSensor_SetActiveLevel(uint8_t level)
{
    s_activeLevel = (level != 0U) ? 1U : 0U;
    LineSensor_ResetFilter();
}

uint8_t LineSensor_GetActiveLevel(void)
{
    return s_activeLevel;
}

static uint8_t s_filtered   = 0U;
static uint8_t s_pending    = 0U;
static uint8_t s_pendingCnt = 0U;

/*
 * 采样一帧并做"连续 N 帧一致才更新"滤波。
 * 返回当前稳定的 8 位掩码。
 */
uint8_t LineSensor_ReadAll(void)
{
    uint8_t sample = LineSensor_SampleRaw();

#if (LINE_FILTER_SAMPLES <= 1)
    s_filtered   = sample;
    s_pending    = sample;
    s_pendingCnt = 0U;
#else
    if (sample == s_filtered) {
        s_pendingCnt = 0U;
    } else if (sample == s_pending) {
        if (s_pendingCnt < 0xFFU) {
            s_pendingCnt++;
        }
        if (s_pendingCnt >= (uint8_t)LINE_FILTER_SAMPLES) {
            s_filtered   = s_pending;
            s_pendingCnt = 0U;
        }
    } else {
        /* 出现新候选值, 从 1 开始计数 */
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
