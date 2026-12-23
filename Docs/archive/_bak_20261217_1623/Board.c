#include "Board.h"
#include "Tick.h"
#include "Motor.h"

#define LED_GPIO            GPIOC
#define LED_GPIO_CLK        RCC_APB2Periph_GPIOC
#define LED_PIN             GPIO_Pin_13

/* TB6612 新车(2026-12-15): 按键 PB12 -> PA0 (SW8, 按下接 GND 低有效) */
#define KEY_GPIO            GPIOA
#define KEY_GPIO_CLK        RCC_APB2Periph_GPIOA
#define KEY_PIN             GPIO_Pin_0

/* 消抖参数: 连续 DB_TIME_MS 毫秒读到同一电平才认为有效 */
#define KEY_DEBOUNCE_MS     20U

/* 看门狗: LSI 约 40kHz, 预分频 64 -> 625Hz 计数, 重装 1250 -> 约 2s */
#define IWDG_RELOAD_VALUE   1250U

static uint8_t  s_keyStable  = 0;       /* 已消抖的稳定电平: 0=松开(高), 1=按下(低) */
static uint8_t  s_keyLast    = 0;       /* 上一次原始采样电平 */
static uint32_t s_keyChangeMs = 0;      /* 原始电平最后一次变化的时间 */
static uint32_t s_lastPressMs = 0;      /* 最近一次按下事件的时间 */

static uint8_t  s_blinkEnable = 0;
static uint32_t s_blinkStartMs = 0;
static uint32_t s_blinkPeriodMs = 500;
static uint32_t s_blinkOnMs = 100;

void Board_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;

    RCC_APB2PeriphClockCmd(LED_GPIO_CLK | KEY_GPIO_CLK, ENABLE);

    /* LED: 推挽输出, 低电平点亮 */
    GPIO_InitStructure.GPIO_Pin   = LED_PIN;
    GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_Out_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(LED_GPIO, &GPIO_InitStructure);
    Led_Off();

    /* KEY: 上拉输入, 按下为低 */
    GPIO_InitStructure.GPIO_Pin  = KEY_PIN;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IPU;
    GPIO_Init(KEY_GPIO, &GPIO_InitStructure);

    /* 初始化消抖状态, 避免上电第一次调用误报按键 */
    s_keyStable   = (GPIO_ReadInputDataBit(KEY_GPIO, KEY_PIN) == 0) ? 1 : 0;
    s_keyLast     = s_keyStable;
    s_keyChangeMs = Tick_GetMs();
}

uint8_t Board_KeyScan(void)
{
    uint8_t  raw;
    uint32_t now = Tick_GetMs();
    uint8_t  event = KEY_EVENT_NONE;

    /* 按下为低电平, 这里统一成 1=按下 便于阅读 */
    raw = (GPIO_ReadInputDataBit(KEY_GPIO, KEY_PIN) == 0) ? 1 : 0;

    if (raw != s_keyLast) {
        s_keyLast     = raw;
        s_keyChangeMs = now;
        return KEY_EVENT_NONE;      /* 抖动中, 本次不产生事件 */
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

void Led_On(void)
{
    GPIO_ResetBits(LED_GPIO, LED_PIN);      /* 板载 LED 低电平亮 */
    s_blinkEnable = 0;
    s_blinkStartMs = Tick_GetMs();
}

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

void Board_WatchdogInit(void)
{
    /* 允许写 IWDG 相关寄存器, 并让调试时暂停计数, 避免打断单步调试 */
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

void Board_FatalStop(void)
{
    /*
     * 紧急停车: 只操作寄存器, 不调用任何库函数,
     * 保证在 HardFault 等异常上下文里也能安全执行。
     */
    Motor_EmergencyStop();

    /* 点亮 LED 提示已进入故障状态 */
    LED_GPIO->BRR = LED_PIN;
}
