/*
 * =====================================================================
 * Encoder.c —— 左右正交编码器测速与健康检测
 * ---------------------------------------------------------------------
 * 所属层次 : 感知
 * 调用节拍 : 5ms (Odometer_Update 内调用); 速度环直接读原始计数
 * 输入     : 左 TIM4 PB6/PB7 · 右 TIM3 PA6/PA7 (TI12 四倍频)
 * 输出     : delta/total/健康/毛刺计数
 * 关键参数 : 812 counts/输出圈 · 单周期 >450 计数视为毛刺
 * 硬件依赖 : TIM4 (左) · TIM3 (右) · 输入上拉 + 数字滤波
 * =====================================================================
 */

#include "Encoder.h"

#ifdef ENC_HOST_TEST
/* 主机端单元测试桩: 用普通内存变量冒充定时器, 避免碰寄存器 */
extern TIM_TypeDef test_tim2;
extern TIM_TypeDef test_tim3;

#define ENC_TIM_LEFT    (&test_tim2)
#define ENC_TIM_RIGHT   (&test_tim3)

#ifndef TIM_EncoderMode_TI12
#define TIM_EncoderMode_TI12    ((uint16_t)0x0003)
#endif
#ifndef TIM_ICPolarity_Rising
#define TIM_ICPolarity_Rising   ((uint16_t)0x0000)
#endif
#ifndef RCC_APB1Periph_TIM2
#define RCC_APB1Periph_TIM2     ((uint32_t)0x00000001)
#endif
#ifndef RCC_APB1Periph_TIM3
#define RCC_APB1Periph_TIM3     ((uint32_t)0x00000002)
#endif

void     TIM_EncoderInterfaceConfig(TIM_TypeDef *TIMx, uint16_t TIM_EncoderMode,
                                    uint16_t TIM_IC1Polarity, uint16_t TIM_IC2Polarity);
void     TIM_SetCounter(TIM_TypeDef *TIMx, uint16_t Counter);
uint16_t TIM_GetCounter(TIM_TypeDef *TIMx);
#else
#define ENC_TIM_LEFT    TIM4
#define ENC_TIM_RIGHT   TIM3
#endif

#define ENC_LEFT_GPIO       GPIOB
#define ENC_LEFT_GPIO_CLK   RCC_APB2Periph_GPIOB
#define ENC_LEFT_PINS       ((uint16_t)(GPIO_Pin_6 | GPIO_Pin_7))

#define ENC_RIGHT_GPIO      GPIOA
#define ENC_RIGHT_GPIO_CLK  RCC_APB2Periph_GPIOA
#define ENC_RIGHT_PINS      ((uint16_t)(GPIO_Pin_6 | GPIO_Pin_7))

/* 单个 5ms 周期计数绝对值超过此值, 判为毛刺 */
#ifndef ENC_GLITCH_COUNTS
#define ENC_GLITCH_COUNTS           450
#endif
/* 无毛刺连续 20 个周期后恢复 healthy */
#define ENC_HEALTH_RECOVER_PERIODS  20
/* 连续毛刺 4 个周期后重同步 lastCnt, 避免一直卡在异常值 */
#define ENC_GLITCH_RESYNC_PERIODS   4

typedef struct {
    uint16_t lastCnt;
    int16_t  delta;
    int32_t  total;
    uint8_t  glitchRun;
} EncSideState;

static EncSideState s_enc[2];
static uint16_t s_glitchCount = 0U;
static uint8_t  s_healthy     = 0U;
static uint8_t  s_goodStreak  = 0U;
static uint8_t  s_inited      = 0U;

#ifndef ENC_HOST_TEST
/* 打开定时器输入数字滤波 (IC1F/IC2F = 0xF), 滤掉电机尖峰 */
static void Encoder_SetInputFilter(TIM_TypeDef *tim)
{
    tim->CCMR1 |= (uint32_t)((0x0FU << 4) | (0x0FU << 12));
}
#endif

/* 兼容旧板重映射; 当前 BoardPins.h 两个宏都是 0, 函数体为空 */
void Encoder_ConfigRemap(void)
{
#if ((ENC_RIGHT_PARTIAL_REMAP != 0) || (ENC_LEFT_PARTIAL_REMAP != 0))
    uint32_t mapr;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_AFIO, ENABLE);

    mapr  = AFIO->MAPR;
    mapr &= ~((0x7UL << 24) | (0x3UL << 10) | (0x3UL << 8));
    mapr |=  (0x2UL << 24);
#if (ENC_RIGHT_PARTIAL_REMAP != 0)
    mapr |=  (0x2UL << 10);
#endif
#if (ENC_LEFT_PARTIAL_REMAP != 0)
    mapr |=  (0x1UL << 8);
#endif
    AFIO->MAPR = mapr;
#endif
}

static uint8_t Encoder_IsGlitch(int32_t d)
{
    return ((d > (int32_t)ENC_GLITCH_COUNTS) ||
            (d < -(int32_t)ENC_GLITCH_COUNTS)) ? 1U : 0U;
}

/*
 * 初始化 TIM3/TIM4 编码器模式与输入脚, 清空计数。
 * 前置: 需在系统时钟与 GPIO 时钟可用后调用。
 */
void Encoder_Init(void)
{
    GPIO_InitTypeDef        gpio;
    TIM_TimeBaseInitTypeDef tb;

    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM4 | RCC_APB1Periph_TIM3, ENABLE);
    RCC_APB2PeriphClockCmd(ENC_LEFT_GPIO_CLK | ENC_RIGHT_GPIO_CLK, ENABLE);

    gpio.GPIO_Mode  = GPIO_Mode_IPU;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;

    gpio.GPIO_Pin   = ENC_LEFT_PINS;
    GPIO_Init(ENC_LEFT_GPIO, &gpio);

    gpio.GPIO_Pin   = ENC_RIGHT_PINS;
    GPIO_Init(ENC_RIGHT_GPIO, &gpio);

    tb.TIM_Prescaler     = 0U;
    tb.TIM_Period        = 0xFFFFU;
    tb.TIM_ClockDivision = TIM_CKD_DIV1;
    tb.TIM_CounterMode   = TIM_CounterMode_Up;
    TIM_TimeBaseInit(ENC_TIM_LEFT, &tb);
    TIM_TimeBaseInit(ENC_TIM_RIGHT, &tb);

    TIM_EncoderInterfaceConfig(ENC_TIM_LEFT, TIM_EncoderMode_TI12,
                               TIM_ICPolarity_Rising, TIM_ICPolarity_Rising);
    TIM_EncoderInterfaceConfig(ENC_TIM_RIGHT, TIM_EncoderMode_TI12,
                               TIM_ICPolarity_Rising, TIM_ICPolarity_Rising);

#ifndef ENC_HOST_TEST
    Encoder_SetInputFilter(ENC_TIM_LEFT);
    Encoder_SetInputFilter(ENC_TIM_RIGHT);
#endif

    TIM_SetCounter(ENC_TIM_LEFT, 0U);
    TIM_SetCounter(ENC_TIM_RIGHT, 0U);
    TIM_Cmd(ENC_TIM_LEFT, ENABLE);
    TIM_Cmd(ENC_TIM_RIGHT, ENABLE);

    s_inited      = 1U;
    s_healthy     = 1U;
    s_goodStreak  = 0U;
    s_glitchCount = 0U;

    Encoder_Reset();
}

/*
 * 每 5ms 采样一次左右计数, 算带符号增量并累加。
 * 毛刺处理: 本周期 delta=0 并计毛刺; 连续 4 拍后重新对齐 lastCnt。
 * 副作用: 更新 s_enc[]/s_glitchCount/s_healthy。
 */
void Encoder_Update(void)
{
    uint8_t side;
    uint8_t glitched = 0U;

    if (!s_inited) {
        return;
    }

    for (side = 0U; side < 2U; side++) {
        TIM_TypeDef *tim = (side == (uint8_t)ENC_LEFT) ? ENC_TIM_LEFT : ENC_TIM_RIGHT;
        uint16_t nowCnt;
        int32_t  d;

        nowCnt = (uint16_t)TIM_GetCounter(tim);

        /* 16 位计数器回绕用有符号差处理 */
        d = (int32_t)(int16_t)(uint16_t)(nowCnt - s_enc[side].lastCnt);

        if (Encoder_IsGlitch(d)) {
            s_enc[side].delta = 0;
            glitched = 1U;

            if (s_glitchCount < 0xFFFFU) {
                s_glitchCount++;
            }
            if (s_enc[side].glitchRun < 0xFFU) {
                s_enc[side].glitchRun++;
            }
            if (s_enc[side].glitchRun >= (uint8_t)ENC_GLITCH_RESYNC_PERIODS) {
                s_enc[side].lastCnt   = nowCnt;
                s_enc[side].glitchRun = 0U;
            }
        } else {
            int32_t signedDelta = d;

            if (side == (uint8_t)ENC_LEFT) {
#if (ENC_LEFT_INVERT)
                signedDelta = -signedDelta;
#endif
            } else {
#if (ENC_RIGHT_INVERT)
                signedDelta = -signedDelta;
#endif
            }

            s_enc[side].lastCnt   = nowCnt;
            s_enc[side].delta     = (int16_t)signedDelta;
            s_enc[side].total    += signedDelta;
            s_enc[side].glitchRun = 0U;
        }
    }

    if (glitched) {
        s_healthy    = 0U;
        s_goodStreak = 0U;
    } else {
        if (s_goodStreak < (uint8_t)ENC_HEALTH_RECOVER_PERIODS) {
            s_goodStreak++;
        }
        if (s_goodStreak >= (uint8_t)ENC_HEALTH_RECOVER_PERIODS) {
            s_healthy = 1U;
        }
    }
}

int16_t Encoder_GetDelta(uint8_t side)
{
    if ((!s_inited) || (side > (uint8_t)ENC_RIGHT)) {
        return 0;
    }
    return s_enc[side].delta;
}

int32_t Encoder_GetTotal(uint8_t side)
{
    if ((!s_inited) || (side > (uint8_t)ENC_RIGHT)) {
        return 0;
    }
    return s_enc[side].total;
}

uint16_t Encoder_ReadRawCount(uint8_t side)
{
    if ((!s_inited) || (side > (uint8_t)ENC_RIGHT)) {
        return 0U;
    }
    return (uint16_t)TIM_GetCounter((side == (uint8_t)ENC_LEFT) ? ENC_TIM_LEFT : ENC_TIM_RIGHT);
}

void Encoder_Reset(void)
{
    uint8_t side;

    for (side = 0U; side < 2U; side++) {
        s_enc[side].delta     = 0;
        s_enc[side].total     = 0;
        s_enc[side].glitchRun = 0U;
        s_enc[side].lastCnt   = 0U;
    }

    /* 已初始化时把基准对齐到当前计数, 避免把历史计数算进第一个增量 */
    if (s_inited) {
        s_enc[ENC_LEFT].lastCnt  = (uint16_t)TIM_GetCounter(ENC_TIM_LEFT);
        s_enc[ENC_RIGHT].lastCnt = (uint16_t)TIM_GetCounter(ENC_TIM_RIGHT);
    }
}

uint8_t Encoder_IsHealthy(void)
{
    if (!s_inited) {
        return 0U;
    }
    return s_healthy;
}

uint16_t Encoder_GetGlitchCount(void)
{
    if (!s_inited) {
        return 0U;
    }
    return s_glitchCount;
}
