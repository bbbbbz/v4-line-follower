/*
 * =====================================================================
 * Tick.c —— 1ms 系统时基与微秒延时
 * ---------------------------------------------------------------------
 * 所属层次 : 系统
 * 调用节拍 : SysTick 1ms 中断 / 按需
 * 输入     : SysTick 中断 · TIM2 计数器
 * 输出     : 毫秒计数与忙等延时
 * 关键参数 : SysTick 1ms · TIM2 1MHz 计数
 * 硬件依赖 : SysTick (中断) · TIM2 (DelayUs 时基)
 * =====================================================================
 */

#include "Tick.h"

#define TICK_TIM            TIM2
#define TICK_TIM_CLK        RCC_APB1Periph_TIM2
#define TICK_TIM_PERIOD     ((uint16_t)0xFFFF)

static volatile uint32_t s_tickMs = 0;
static uint8_t  s_tickReady = 0;

/*
 * 计算 TIM2 预分频, 使计数频率固定为 1MHz。
 * 注意 APB1 分频不为 1 时, TIM2 时钟是 PCLK1 的 2 倍。
 */
static uint16_t Tick_CalcTimerPrescaler(void)
{
    RCC_ClocksTypeDef clocks;
    uint32_t timClk;
    uint32_t psc;

    RCC_GetClocksFreq(&clocks);

    if ((RCC->CFGR & RCC_CFGR_PPRE1) == RCC_CFGR_PPRE1_DIV1) {
        timClk = clocks.PCLK1_Frequency;
    } else {
        timClk = clocks.PCLK1_Frequency * 2U;
    }

    if (timClk < 1000000U) {
        timClk = 1000000U;
    }

    psc = (timClk / 1000000U);
    if (psc > 0x10000U) {
        psc = 0x10000U;
    }
    if (psc == 0U) {
        psc = 1U;
    }
    return (uint16_t)(psc - 1U);
}

/*
 * 启动 SysTick(1ms) 和 TIM2(1MHz, 供 DelayUs)。
 * 前置条件: SystemCoreClock 已由启动代码设好。
 */
void Tick_Init(void)
{
    TIM_TimeBaseInitTypeDef TIM_TimeBaseStructure;

    SysTick->CTRL = 0;
    SysTick->LOAD = (uint32_t)((SystemCoreClock / 1000U) - 1U);
    SysTick->VAL  = 0;
    SysTick->CTRL = SysTick_CTRL_CLKSOURCE_Msk |
                    SysTick_CTRL_TICKINT_Msk   |
                    SysTick_CTRL_ENABLE_Msk;
    s_tickReady = 1;

    RCC_APB1PeriphClockCmd(TICK_TIM_CLK, ENABLE);

    TIM_TimeBaseStructure.TIM_Prescaler     = Tick_CalcTimerPrescaler();
    TIM_TimeBaseStructure.TIM_Period        = TICK_TIM_PERIOD;
    TIM_TimeBaseStructure.TIM_ClockDivision = TIM_CKD_DIV1;
    TIM_TimeBaseStructure.TIM_CounterMode   = TIM_CounterMode_Up;
    TIM_TimeBaseInit(TICK_TIM, &TIM_TimeBaseStructure);

    TIM_SetCounter(TICK_TIM, 0);
    TIM_Cmd(TICK_TIM, ENABLE);
}

/* 由 SysTick_Handler 调用, 1ms 加一 */
void Tick_Inc(void)
{
    s_tickMs++;
}

uint32_t Tick_GetMs(void)
{
    return s_tickMs;
}

uint32_t Tick_ElapsedMs(uint32_t start)
{
    return (uint32_t)(s_tickMs - start);
}

uint8_t Tick_TimeoutMs(uint32_t start, uint32_t ms)
{
    return (Tick_ElapsedMs(start) >= ms) ? 1 : 0;
}

/* 阻塞等待 ms 毫秒; 必须已调用 Tick_Init */
void Tick_DelayMs(uint32_t ms)
{
    uint32_t start;

    if (!s_tickReady || ms == 0) {
        return;
    }
    start = s_tickMs;
    while (Tick_ElapsedMs(start) < ms) {
        __WFI();
    }
}

/* 基于 TIM2 的微秒级忙等; 单次最多 50ms, 超过自动分段 */
void Tick_DelayUs(uint32_t us)
{
    while (us > 0U) {
        uint32_t chunk;
        uint32_t start;

        chunk = (us > 50000UL) ? 50000UL : us;
        start = TIM_GetCounter(TICK_TIM);
        while ((uint16_t)(TIM_GetCounter(TICK_TIM) - (uint16_t)start) < (uint16_t)chunk) {
            /* 忙等 1MHz 计数, 直到走过 chunk 个计数 */
        }
        us -= chunk;
    }
}
