/*
 * =====================================================================
 * Motor.c —— TB6612 两路直流电机底层驱动
 * ---------------------------------------------------------------------
 * 所属层次 : 执行
 * 调用节拍 : 按需 (速度环 10ms / 转弯 5ms / 台架命令)
 * 输入     : 速度百分比 (-100..100) 或 raw PWM (-240..240)
 * 输出     : TIM1 CH1=PA8 右轮 · TIM1 CH4=PA11 左轮
 * 关键参数 : TIM1 1MHz 计数 / 默认 5kHz · 满量程 255 · 有效上限 240
 * 硬件依赖 : TB6612: 左 IN1=PB12 IN2=PB13, 右 IN1=PB15 IN2=PB14; 两路均反相安装
 *            方向反转由 motorPin[].invert 统一处理, 上层只管正=前进。
 * =====================================================================
 */

#include "Motor.h"

#define MOTOR_PWM_GPIO      GPIOA
#define MOTOR_PWM_TIM       TIM1
#define MOTOR_PWM_GPIO_CLK  RCC_APB2Periph_GPIOA
#define MOTOR_PWM_TIM_CLK   RCC_APB2Periph_TIM1

#define MOTOR_DIR_GPIO      GPIOB
#define MOTOR_DIR_GPIO_CLK  RCC_APB2Periph_GPIOB
#define MOTOR_DIR_PIN_MASK  (GPIO_Pin_12 | GPIO_Pin_13 | GPIO_Pin_14 | GPIO_Pin_15)
#define MOTOR_DIR_BRR_MASK  ((uint16_t)0xF000)

#define MOTOR_TIM_CLK_HZ    1000000UL
#define MOTOR_TIM_PRESCALER ((uint16_t)72 - 1)

#define MOTOR_PWM_DEFAULT_HZ    5000UL
#define MOTOR_PWM_MIN_HZ        16UL
#define MOTOR_PWM_MAX_HZ        20000UL
#define MOTOR_PWM_PERIOD_MAX    0xFFFFU

typedef struct {
    uint16_t pwmPin;
    uint16_t in1Pin;
    uint16_t in2Pin;
    uint8_t  invert;
} MotorPin_t;

/* 索引与 MOTOR_* 编号对应; 仅 LEFT_REAR(1) 与 RIGHT_REAR(3) 实际接线 */
static const MotorPin_t motorPin[4] = {
    { 0, 0, 0, 0 },
    { 0, GPIO_Pin_12, GPIO_Pin_13, 1 },   /* 左后: 反相 */
    { 0, 0, 0, 0 },
    { 0, GPIO_Pin_15, GPIO_Pin_14, 1 },   /* 右后: 反相 */
};

static int16_t  motorSpeed[4]  = { 0, 0, 0, 0 };
static uint16_t s_pwmPeriod     = (uint16_t)(MOTOR_TIM_CLK_HZ / MOTOR_PWM_DEFAULT_HZ);
static uint32_t s_pwmFreqHz     = MOTOR_PWM_DEFAULT_HZ;
static uint8_t  s_motorReady    = 0;

/* 诊断时排除的方向脚位图, 正常为 0 */
static uint16_t s_dirPinExclude = 0;

static uint16_t Motor_DirPinsOf(int motor)
{
    return (uint16_t)(motorPin[motor].in1Pin | motorPin[motor].in2Pin);
}

/*
 * 根据速度符号设置 H 桥方向脚。
 * 正速度: IN1=1/IN2=0; 负速度: IN1=0/IN2=1; 0: IN1=IN2=0 (滑行)。
 * invert=1 的通道会把符号取反 (补偿电机线序)。
 */
static void Motor_SetDirection(int motor, int16_t speed)
{
    uint16_t in1 = motorPin[motor].in1Pin;
    uint16_t in2 = motorPin[motor].in2Pin;
    int16_t  dir = speed;

    if ((s_dirPinExclude & Motor_DirPinsOf(motor)) != 0U) {
        return;
    }

    if (motorPin[motor].invert) {
        dir = (int16_t)(-dir);
    }

    if (dir > 0) {
        GPIO_SetBits(MOTOR_DIR_GPIO, in1);
        GPIO_ResetBits(MOTOR_DIR_GPIO, in2);
    } else if (dir < 0) {
        GPIO_ResetBits(MOTOR_DIR_GPIO, in1);
        GPIO_SetBits(MOTOR_DIR_GPIO, in2);
    } else {
        GPIO_ResetBits(MOTOR_DIR_GPIO, (uint16_t)(in1 | in2));
    }
}

/* 速度百分比 -> TIM 比较值 (0..s_pwmPeriod) */
static uint16_t Motor_SpeedToCompare(int16_t speed)
{
    uint32_t magnitude;

    if (speed < 0) {
        speed = (int16_t)(-speed);
    }
    magnitude = (uint32_t)speed;
    if (magnitude > MOTOR_SPEED_MAX) {
        magnitude = MOTOR_SPEED_MAX;
    }
    return (uint16_t)((magnitude * (uint32_t)s_pwmPeriod) / MOTOR_SPEED_MAX);
}

/*
 * 初始化方向脚与 TIM1 PWM (CH1/CH4), 上电全部停转。
 * 副作用: 配置 GPIOA/GPIOB/TIM1; 高级定时器必须开关 MOE 才有输出。
 */
void Motor_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;
    TIM_TimeBaseInitTypeDef TIM_TimeBaseStructure;
    TIM_OCInitTypeDef TIM_OCInitStructure;
    uint8_t i;

    RCC_APB2PeriphClockCmd(MOTOR_PWM_GPIO_CLK | MOTOR_DIR_GPIO_CLK | MOTOR_PWM_TIM_CLK, ENABLE);

    {
        uint16_t cfgMask = (uint16_t)(MOTOR_DIR_PIN_MASK & (uint16_t)~s_dirPinExclude);

        GPIO_InitStructure.GPIO_Pin   = cfgMask;
        GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_Out_PP;
        GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
        GPIO_Init(MOTOR_DIR_GPIO, &GPIO_InitStructure);
        GPIO_ResetBits(MOTOR_DIR_GPIO, cfgMask);
    }

    /* PWM 输出脚: PA8 (TIM1 CH1 右轮) + PA11 (TIM1 CH4 左轮) */
    GPIO_InitStructure.GPIO_Pin  = GPIO_Pin_8 | GPIO_Pin_11;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(MOTOR_PWM_GPIO, &GPIO_InitStructure);

    TIM_TimeBaseStructure.TIM_Prescaler     = MOTOR_TIM_PRESCALER;
    TIM_TimeBaseStructure.TIM_Period        = (uint16_t)(s_pwmPeriod - 1U);
    TIM_TimeBaseStructure.TIM_ClockDivision = TIM_CKD_DIV1;
    TIM_TimeBaseStructure.TIM_CounterMode   = TIM_CounterMode_Up;
    TIM_TimeBaseStructure.TIM_RepetitionCounter = 0;
    TIM_TimeBaseInit(MOTOR_PWM_TIM, &TIM_TimeBaseStructure);

    TIM_OCStructInit(&TIM_OCInitStructure);
    TIM_OCInitStructure.TIM_OCMode      = TIM_OCMode_PWM1;
    TIM_OCInitStructure.TIM_OutputState = TIM_OutputState_Enable;
    TIM_OCInitStructure.TIM_Pulse       = 0;
    TIM_OCInitStructure.TIM_OCPolarity  = TIM_OCPolarity_High;

    TIM_OC1Init(MOTOR_PWM_TIM, &TIM_OCInitStructure);
    TIM_OC4Init(MOTOR_PWM_TIM, &TIM_OCInitStructure);

    TIM_OC1PreloadConfig(MOTOR_PWM_TIM, TIM_OCPreload_Enable);
    TIM_OC4PreloadConfig(MOTOR_PWM_TIM, TIM_OCPreload_Enable);
    TIM_ARRPreloadConfig(MOTOR_PWM_TIM, ENABLE);

    TIM_CtrlPWMOutputs(MOTOR_PWM_TIM, ENABLE);
    TIM_Cmd(MOTOR_PWM_TIM, ENABLE);

    for (i = 0; i < 4; i++) {
        motorSpeed[i] = 0;
        Motor_SetDirection(i, 0);
    }
    Motor_Update();

    s_motorReady = 1;
}

void Motor_Set(int motor, int16_t speed)
{
    if (motor < 0 || motor > 3) {
        return;
    }
    if (speed > MOTOR_SPEED_MAX) {
        speed = MOTOR_SPEED_MAX;
    }
    if (speed < MOTOR_SPEED_MIN) {
        speed = MOTOR_SPEED_MIN;
    }

    motorSpeed[motor] = speed;
    Motor_SetDirection(motor, speed);
    Motor_Update();
}

/*
 * raw PWM 接口: 把 -240..240 线性换算成 -100..100 后写入两路后轮。
 * 速度环 (SpeedLoop) 通过这个口输出, 避免百分比通路再做一次换算。
 */
void Motor_SetPwmRaw(int16_t left, int16_t right)
{
    int32_t pct;

    pct = ((int32_t)left * MOTOR_SPEED_MAX) / (int32_t)MOTOR_RAW_PWM_MAX;
    if (pct > MOTOR_SPEED_MAX) { pct = MOTOR_SPEED_MAX; }
    else if (pct < MOTOR_SPEED_MIN) { pct = MOTOR_SPEED_MIN; }
    motorSpeed[MOTOR_LEFT_REAR] = (int16_t)pct;
    Motor_SetDirection(MOTOR_LEFT_REAR, (int16_t)pct);

    pct = ((int32_t)right * MOTOR_SPEED_MAX) / (int32_t)MOTOR_RAW_PWM_MAX;
    if (pct > MOTOR_SPEED_MAX) { pct = MOTOR_SPEED_MAX; }
    else if (pct < MOTOR_SPEED_MIN) { pct = MOTOR_SPEED_MIN; }
    motorSpeed[MOTOR_RIGHT_REAR] = (int16_t)pct;
    Motor_SetDirection(MOTOR_RIGHT_REAR, (int16_t)pct);

    Motor_Update();
}

void Motor_SetAll(int16_t lf, int16_t lr, int16_t rf, int16_t rr)
{
    int16_t request[4];
    uint8_t i;

    request[MOTOR_LEFT_FRONT]  = lf;
    request[MOTOR_LEFT_REAR]   = lr;
    request[MOTOR_RIGHT_FRONT] = rf;
    request[MOTOR_RIGHT_REAR]  = rr;

    for (i = 0; i < 4; i++) {
        int16_t speed = request[i];
        if (speed > MOTOR_SPEED_MAX) {
            speed = MOTOR_SPEED_MAX;
        }
        if (speed < MOTOR_SPEED_MIN) {
            speed = MOTOR_SPEED_MIN;
        }
        motorSpeed[i] = speed;
        Motor_SetDirection(i, speed);
    }
    Motor_Update();
}

void Motor_Drive(int16_t left_speed, int16_t right_speed)
{
    Motor_SetAll(left_speed, left_speed, right_speed, right_speed);
}

/* 全部通道断电滑行 (PWM=0, 方向脚全低) */
void Motor_StopAll(void)
{
    Motor_SetAll(0, 0, 0, 0);
}

/* 全部通道刹车: 方向脚全高 + PWM 比较值顶到周期值 */
void Motor_BrakeAll(void)
{
    uint8_t i;

    for (i = 0; i < 4; i++) {
        motorSpeed[i] = 0;
        if ((s_dirPinExclude & Motor_DirPinsOf(i)) != 0U) {
            continue;
        }
        GPIO_SetBits(MOTOR_DIR_GPIO, motorPin[i].in1Pin);
        GPIO_SetBits(MOTOR_DIR_GPIO, motorPin[i].in2Pin);
    }

    TIM_SetCompare1(MOTOR_PWM_TIM, s_pwmPeriod);
    TIM_SetCompare4(MOTOR_PWM_TIM, s_pwmPeriod);
}

#ifdef MOTOR_RIGHT_TRIM
/* 右轮千分比配平: 把右轮比较值乘以 MOTOR_RIGHT_TRIM/1000 */
static uint16_t Motor_RightCompare(int16_t speed)
{
    int64_t mag = speed;
    if (mag < 0) {
        mag = -mag;
    }
    if (mag > (int64_t)MOTOR_SPEED_MAX) {
        mag = (int64_t)MOTOR_SPEED_MAX;
    }
    mag = (mag * (int64_t)MOTOR_RIGHT_TRIM) / 1000;
    if (mag > (int64_t)MOTOR_SPEED_MAX) {
        mag = (int64_t)MOTOR_SPEED_MAX;
    }
    return (uint16_t)((mag * (uint32_t)s_pwmPeriod) / MOTOR_SPEED_MAX);
}
#endif

/* 把 motorSpeed 写到 TIM1: CH1=右轮, CH4=左轮 (注意通道顺序) */
void Motor_Update(void)
{
#ifdef MOTOR_RIGHT_TRIM
    TIM_SetCompare1(MOTOR_PWM_TIM, Motor_RightCompare(motorSpeed[MOTOR_RIGHT_REAR]));
#else
    TIM_SetCompare1(MOTOR_PWM_TIM, Motor_SpeedToCompare(motorSpeed[MOTOR_RIGHT_REAR]));
#endif
    TIM_SetCompare4(MOTOR_PWM_TIM, Motor_SpeedToCompare(motorSpeed[MOTOR_LEFT_REAR]));
}

/* 运行时改 PWM 频率 (16..20000Hz), 会立即重设 ARR 并刷新两路比较值 */
void Motor_SetPwmFrequency(uint32_t freqHz)
{
    uint32_t period;

    if (!s_motorReady) {
        return;
    }
    if (freqHz < MOTOR_PWM_MIN_HZ) {
        freqHz = MOTOR_PWM_MIN_HZ;
    }
    if (freqHz > MOTOR_PWM_MAX_HZ) {
        freqHz = MOTOR_PWM_MAX_HZ;
    }

    period = MOTOR_TIM_CLK_HZ / freqHz;
    if (period == 0U) {
        period = 1U;
    }
    if (period > MOTOR_PWM_PERIOD_MAX) {
        period = MOTOR_PWM_PERIOD_MAX;
    }

    s_pwmPeriod = (uint16_t)period;
    s_pwmFreqHz = MOTOR_TIM_CLK_HZ / (uint32_t)s_pwmPeriod;

    TIM_Cmd(MOTOR_PWM_TIM, DISABLE);
    TIM_SetAutoreload(MOTOR_PWM_TIM, (uint16_t)(s_pwmPeriod - 1U));
    TIM_GenerateEvent(MOTOR_PWM_TIM, TIM_EventSource_Update);
    TIM_Cmd(MOTOR_PWM_TIM, ENABLE);

    Motor_Update();
}

uint32_t Motor_GetPwmFrequency(void)
{
    return s_pwmFreqHz;
}

int16_t Motor_GetSpeed(int motor)
{
    if (motor < 0 || motor > 3) {
        return 0;
    }
    return motorSpeed[motor];
}

void Motor_ExcludeDirPins(uint16_t pinMask)
{
    s_dirPinExclude = pinMask;
}

uint16_t Motor_GetExcludedDirPins(void)
{
    return s_dirPinExclude;
}

uint16_t Motor_GetDirPinMask(int motor)
{
    if (motor < 0 || motor > 3) {
        return 0;
    }
    return Motor_DirPinsOf(motor);
}

/* 紧急停止: 直接清定时器与方向寄存器, 不经过常规 API (可用于 HardFault) */
void Motor_EmergencyStop(void)
{
    MOTOR_PWM_TIM->CCER = 0;
    MOTOR_PWM_TIM->CR1  = 0;

    /* 关高级定时器主输出 */
    MOTOR_PWM_TIM->BDTR &= ~((uint16_t)0x8000U);

    MOTOR_DIR_GPIO->BRR = (uint16_t)(MOTOR_DIR_BRR_MASK & (uint16_t)~s_dirPinExclude);
}
