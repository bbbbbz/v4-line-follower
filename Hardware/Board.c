/*
 * =====================================================================
 * Board.c —— 按键、LED、看门狗与复位原因
 * ---------------------------------------------------------------------
 * 所属层次 : 板级
 * 调用节拍 : 5ms 按键扫描 / 主循环刷灯 / 主循环喂狗
 * 输入     : PA0 按键(低有效) · PC13 LED(低点亮) · IWDG
 * 输出     : 按键事件 · LED 状态 · 复位原因
 * 关键参数 : 消抖 20ms · 看门狗约 2s (LSI 40kHz / 64 / 1250)
 * 硬件依赖 : PA0 按键 · PC13 LED · IWDG
 * =====================================================================
 */

#include "Board.h"
#include "Tick.h"
#include "Motor.h"

#define LED_GPIO            GPIOC
#define LED_GPIO_CLK        RCC_APB2Periph_GPIOC
#define LED_PIN             GPIO_Pin_13

#define KEY_GPIO            GPIOA
#define KEY_GPIO_CLK        RCC_APB2Periph_GPIOA
#define KEY_PIN             GPIO_Pin_0

#define KEY_DEBOUNCE_MS     20U

#define IWDG_RELOAD_VALUE   1250U

static uint8_t  s_keyStable  = 0;
static uint8_t  s_keyLast    = 0;
static uint32_t s_keyChangeMs = 0;
static uint32_t s_lastPressMs = 0;

static uint8_t  s_blinkEnable = 0;
static uint32_t s_blinkStartMs = 0;
static uint32_t s_blinkPeriodMs = 500;
static uint32_t s_blinkOnMs = 100;

/*
 * 初始化 LED 与按键 GPIO, 并用当前电平作为按键初态。
 * 副作用: 写 GPIOC/GPIOC/GPIOA 寄存器; 要求 Tick 已初始化。
 */
void Board_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;

    RCC_APB2PeriphClockCmd(LED_GPIO_CLK | KEY_GPIO_CLK, ENABLE);

    GPIO_InitStructure.GPIO_Pin   = LED_PIN;
    GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_Out_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(LED_GPIO, &GPIO_InitStructure);
    Led_Off();

    GPIO_InitStructure.GPIO_Pin  = KEY_PIN;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IPU;
    GPIO_Init(KEY_GPIO, &GPIO_InitStructure);

    /* 上电时按键可能处于按下状态, 以实际电平为初态避免误触发 */
    s_keyStable   = (GPIO_ReadInputDataBit(KEY_GPIO, KEY_PIN) == 0) ? 1 : 0;
    s_keyLast     = s_keyStable;
    s_keyChangeMs = Tick_GetMs();
}

/*
 * 20ms 消抖扫描 PA0。
 * 返回: 本拍产生的 KEY_EVENT_PRESS / RELEASE / NONE。
 */
uint8_t Board_KeyScan(void)
{
    uint8_t  raw;
    uint32_t now = Tick_GetMs();
    uint8_t  event = KEY_EVENT_NONE;

    raw = (GPIO_ReadInputDataBit(KEY_GPIO, KEY_PIN) == 0) ? 1 : 0;

    if (raw != s_keyLast) {
        s_keyLast     = raw;
        s_keyChangeMs = now;
        return KEY_EVENT_NONE;
    }

    if (raw != s_keyStable && Tick_TimeoutMs(s_keyChangeMs, KEY_DEBOUNCE_MS)) {
        s_keyStable = raw;
        if (raw) {
            s_lastPressMs = now;
            event = KEY_EVENT_PRESS;
        } else {
            event = KEY_EVENT_RELEASE;
        }
    }
    return event;
}

uint32_t Board_GetLastPressMs(void)
{
    return s_lastPressMs;
}

/* 点亮 LED(低有效), 并取消闪烁 */
void Led_On(void)
{
    GPIO_ResetBits(LED_GPIO, LED_PIN);
    s_blinkEnable = 0;
    s_blinkStartMs = Tick_GetMs();
}

/* 熄灭 LED(高有效) */
void Led_Off(void)
{
    GPIO_SetBits(LED_GPIO, LED_PIN);
    s_blinkEnable = 0;
}

void Led_Toggle(void)
{
    if (GPIO_ReadOutputDataBit(LED_GPIO, LED_PIN) == Bit_RESET) {
        GPIO_SetBits(LED_GPIO, LED_PIN);
    } else {
        GPIO_ResetBits(LED_GPIO, LED_PIN);
    }
}

void Led_Blink(uint32_t periodMs, uint32_t onMs)
{
    if (periodMs == 0U) {
        return;
    }
    if (onMs > periodMs) {
        onMs = periodMs;
    }

    s_blinkPeriodMs = periodMs;
    s_blinkOnMs     = onMs;
    s_blinkEnable   = 1;
    s_blinkStartMs  = Tick_GetMs();
}

void Board_LedRefresh(void)
{
    uint32_t phase;

    if (!s_blinkEnable) {
        return;
    }
    phase = Tick_ElapsedMs(s_blinkStartMs) % s_blinkPeriodMs;
    if (phase < s_blinkOnMs) {
        GPIO_ResetBits(LED_GPIO, LED_PIN);
    } else {
        GPIO_SetBits(LED_GPIO, LED_PIN);
    }
}

/* 启动独立看门狗: LSI 40kHz / 64 = 625Hz, 重装 1250 约 2s; 调试停住时喂狗 */
void Board_WatchdogInit(void)
{
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_BKP | RCC_APB1Periph_PWR, ENABLE);
    DBGMCU_Config(DBGMCU_IWDG_STOP, ENABLE);

    IWDG_WriteAccessCmd(IWDG_WriteAccess_Enable);
    IWDG_SetPrescaler(IWDG_Prescaler_64);
    IWDG_SetReload(IWDG_RELOAD_VALUE);
    IWDG_ReloadCounter();
    IWDG_Enable();
}

void Board_WatchdogKick(void)
{
    IWDG_ReloadCounter();
}

uint8_t Board_GetResetCause(void)
{
    uint8_t cause = BOARD_RESET_UNKNOWN;

    if (RCC_GetFlagStatus(RCC_FLAG_IWDGRST) != RESET) {
        cause = BOARD_RESET_WATCHDOG;
    } else if (RCC_GetFlagStatus(RCC_FLAG_SFTRST) != RESET) {
        cause = BOARD_RESET_SOFTWARE;
    } else if (RCC_GetFlagStatus(RCC_FLAG_PORRST) != RESET) {
        cause = BOARD_RESET_POWERON;
    }

    RCC_ClearFlag();
    return cause;
}

/* 严重故障处理: 立即切断电机输出并点亮 LED */
void Board_FatalStop(void)
{
    Motor_EmergencyStop();
    LED_GPIO->BRR = LED_PIN;
}
