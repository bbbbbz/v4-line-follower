#include "Motor.h"

/* ---------------- 引脚与外设定义 ---------------- */
/*
 * ===== TB6612 新车移植 (2026-12-15) =====
 * 老车: TIM4 四路 PWM(PB6~PB9) + 方向线 PA0~PA7 (L298N 四通道)
 * 新车: TIM1 两路 PWM(CH4=PA11 左 / CH1=PA8 右) + 方向线 PB12/13(左) PB15/14(右)
 *
 * 保留 V4 的四通道 API 与 motorSpeed[4] 框架不动, 只做通道映射:
 *   LEFT_REAR  -> TIM1_CH4 (PA11) + PB12/PB13
 *   RIGHT_REAR -> TIM1_CH1 (PA8)  + PB15/PB14
 *   LEFT_FRONT / RIGHT_FRONT -> 无硬件, 空操作(调用会落到同一个通道, 见 Motor_Update)
 * 上层 Drive/SpeedLoop 只调用 SetPwmRaw/Drive/Arc/Pivot, 全部走 REAR 通道, 不受影响。
 *
 * TIM1 是高级定时器: 必须 TIM_CtrlPWMOutputs(TIM1, ENABLE) 开 MOE, 否则无输出。
 * Tick.c 的微秒时基已从 TIM1 挪到 TIM2, 两者不再冲突。
 */
#define MOTOR_PWM_GPIO      GPIOA
#define MOTOR_PWM_TIM       TIM1
#define MOTOR_PWM_GPIO_CLK  RCC_APB2Periph_GPIOA
#define MOTOR_PWM_TIM_CLK   RCC_APB2Periph_TIM1

/* 方向线: 左 PB12/PB13, 右 PB15/PB14 (全在 GPIOB) */
#define MOTOR_DIR_GPIO      GPIOB
#define MOTOR_DIR_GPIO_CLK  RCC_APB2Periph_GPIOB
#define MOTOR_DIR_PIN_MASK  (GPIO_Pin_12 | GPIO_Pin_13 | GPIO_Pin_14 | GPIO_Pin_15)
#define MOTOR_DIR_BRR_MASK  ((uint16_t)0xF000)

/* TIM1 计数时钟: 72MHz / 72 = 1MHz, 周期值 = 1MHz / 目标频率 */
#define MOTOR_TIM_CLK_HZ    1000000UL
#define MOTOR_TIM_PRESCALER ((uint16_t)72 - 1)

/* 默认 PWM 频率: L298N 在 1~5kHz 下开关损耗与噪声较均衡,
 * 且周期 >= 100 时 100 级调速分辨率不会被压缩。 */
#define MOTOR_PWM_DEFAULT_HZ    5000UL
#define MOTOR_PWM_MIN_HZ        16UL        /* 1MHz / 65535, 对应最大周期 62500 */
#define MOTOR_PWM_MAX_HZ        20000UL
#define MOTOR_PWM_PERIOD_MAX    0xFFFFU     /* ARR 是 16 位 */

typedef struct {
    uint16_t pwmPin;    /* TIM4 通道对应引脚 */
    uint16_t in1Pin;    /* 方向线 1 */
    uint16_t in2Pin;    /* 方向线 2 */
    uint8_t  invert;    /* 1 = 该电机正反转定义与默认相反 */
} MotorPin_t;

/* 顺序: 左前, 左后, 右前, 右后
 * invert 用于适配实际机械安装方向: 若某个轮子转反了, 把它改成 1 即可。
 *
 * TB6612 新车只有两路 H 桥: 左后(LR) 与右后(RR) 各自独占一对方向脚。
 * 左前(LF) / 右前(RF) 是空通道 —— in1/in2 必须写 0, 不能沿用 LR/RR 的脚!
 * 否则 Motor_SetAll(0,left,0,right) 会先按 LF 的 (0,0) 把 PB12/PB13 拉低,
 * 再按 LR 写方向: 本次"碰巧"靠调用顺序没出事, 但只要哪天先写 LF 非零、
 * 或有人调 Motor_Set(MOTOR_LEFT_FRONT, x), 就会直接改掉真电机的方向。 */
static const MotorPin_t motorPin[4] = {
    { 0, 0, 0, 0 },   /* 左前 LF: 无硬件, 不持有任何引脚 */
    { 0, GPIO_Pin_12, GPIO_Pin_13, 1 },   /* 左后 LR: 实际驱动 -> TIM1_CH4(PA11) + PB12/PB13 */
    { 0, 0, 0, 0 },   /* 右前 RF: 无硬件, 不持有任何引脚 */
    { 0, GPIO_Pin_15, GPIO_Pin_14, 1 },   /* 右后 RR: 实际驱动 -> TIM1_CH1(PA8)  + PB15/PB14 */
};
/*
 * TB6612 新车注:
 *   - 新车只有两路电机, 上层只用 MOTOR_LEFT_REAR / MOTOR_RIGHT_REAR 两个通道,
 *     LEFT_FRONT / RIGHT_FRONT 保持空壳(不出现在 SetPwmRaw/Drive 的调用路径)。
 *   - AIN1=PB12/AIN2=PB13 控制左轮; BIN1=PB15/BIN2=PB14 控制右轮
 *     (与原理图 U18 一致; 基础版本 Motor.c 的方向定义已验证正向=IN1高/IN2低)。
 *   - pwmPin 字段是死字段(与老车一样), 真正决定 PWM 脚的是 TIM1 硬件通道:
 *     CH1=PA8(右), CH4=PA11(左)。
 */

static int16_t  motorSpeed[4]  = { 0, 0, 0, 0 };
static uint16_t s_pwmPeriod     = (uint16_t)(MOTOR_TIM_CLK_HZ / MOTOR_PWM_DEFAULT_HZ);
static uint32_t s_pwmFreqHz     = MOTOR_PWM_DEFAULT_HZ;
static uint8_t  s_motorReady    = 0;

/*
 * V5: 被"征用"的方向线脚。这些位为 1 时, 对应通道的方向线
 * 既不会被配置成推挽输出, 也不会被写入。
 *
 * 为什么要这个机制: V5 要把 PA0/PA1 (TIM2_CH1/CH2) 与 PA6/PA7
 * (TIM3_CH1/CH2) 拿去接硬件正交编码器。若本层照旧把 PA0~PA7 全部
 * 配成 Out_PP, 就会:
 *   1) 把编码器的输入脚变成输出 -> 编码器信号被短路到我们的输出电平;
 *   2) 抢占定时器通道的复用输入 -> TIM2/TIM3 永远收不到边沿。
 * 两种后果都是"编码器读数为 0 或乱跳", 且与接线错误的症状完全一样。
 *
 * 默认 0 = 四个通道的方向线全部照旧配置, 即不改变 V3/V4 行为。
 * 由 Drive_Init() 在 Motor_Init() 之前按"哪些通道真的在用"来设置。
 */
static uint16_t s_dirPinExclude = 0;

/* 取某通道两根方向线的引脚掩码 */
static uint16_t Motor_DirPinsOf(int motor)
{
    return (uint16_t)(motorPin[motor].in1Pin | motorPin[motor].in2Pin);
}

/* ---------------- 内部函数 ---------------- */

static void Motor_SetDirection(int motor, int16_t speed)
{
    uint16_t in1 = motorPin[motor].in1Pin;
    uint16_t in2 = motorPin[motor].in2Pin;
    int16_t  dir = speed;

    /* V5: 被征用的方向线脚一律不动(它们现在属于编码器) */
    if ((s_dirPinExclude & Motor_DirPinsOf(motor)) != 0U) {
        return;
    }

    if (motorPin[motor].invert) {
        dir = (int16_t)(-dir);
    }

    if (dir > 0) {
        /* 正转: IN1 高, IN2 低 */
        GPIO_SetBits(MOTOR_DIR_GPIO, in1);
        GPIO_ResetBits(MOTOR_DIR_GPIO, in2);
    } else if (dir < 0) {
        /* 反转: IN1 低, IN2 高 */
        GPIO_ResetBits(MOTOR_DIR_GPIO, in1);
        GPIO_SetBits(MOTOR_DIR_GPIO, in2);
    } else {
        /* 停止: 两根都拉低, 电机滑行 */
        GPIO_ResetBits(MOTOR_DIR_GPIO, (uint16_t)(in1 | in2));
    }
}

/* 把 -100~+100 的目标速度换算成比较值 */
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

/* ---------------- 对外接口 ---------------- */

void Motor_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;
    TIM_TimeBaseInitTypeDef TIM_TimeBaseStructure;
    TIM_OCInitTypeDef TIM_OCInitStructure;
    uint8_t i;

    RCC_APB2PeriphClockCmd(MOTOR_PWM_GPIO_CLK | MOTOR_DIR_GPIO_CLK | MOTOR_PWM_TIM_CLK, ENABLE);

    /* ---- 方向口: PB12~PB15 推挽输出, 先全部拉低(滑行) ---- */
    {
        /*
         * V5: 把被征用的脚从配置掩码里剔掉。
         * 注意"配置"与"拉低"用的是两个掩码:
         *   cfgMask   = 真正要初始化成输出的脚(排除被征用的)
         *   clearMask = 同样排除被征用的脚, 否则 GPIO_ResetBits 会把
         *               编码器输入脚拉低 —— 那会经内部下拉影响霍尔输出电平,
         *               轻则丢脉冲, 重则一直读 0。
         */
        uint16_t cfgMask   = (uint16_t)(MOTOR_DIR_PIN_MASK & (uint16_t)~s_dirPinExclude);

        GPIO_InitStructure.GPIO_Pin   = cfgMask;
        GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_Out_PP;
        GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
        GPIO_Init(MOTOR_DIR_GPIO, &GPIO_InitStructure);
        GPIO_ResetBits(MOTOR_DIR_GPIO, cfgMask);
    }

    /* ---- PWM 口: PA8(CH1,右) / PA11(CH4,左) 复用推挽 ---- */
    GPIO_InitStructure.GPIO_Pin  = GPIO_Pin_8 | GPIO_Pin_11;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(MOTOR_PWM_GPIO, &GPIO_InitStructure);

    /* ---- TIM1 时基 ---- */
    TIM_TimeBaseStructure.TIM_Prescaler     = MOTOR_TIM_PRESCALER;
    TIM_TimeBaseStructure.TIM_Period        = (uint16_t)(s_pwmPeriod - 1U);
    TIM_TimeBaseStructure.TIM_ClockDivision = TIM_CKD_DIV1;
    TIM_TimeBaseStructure.TIM_CounterMode   = TIM_CounterMode_Up;
    /*
     * ★ TIM1 是高级定时器, 多一个重复计数器 RCR; 本工程标准库的
     *   TIM_TimeBaseInit() 会无条件把该字段写进 TIM1->RCR(老车 TIM4 没这个
     *   寄存器, 所以 V4 从来不赋这个字段也没事)。局部变量未初始化时是栈上
     *   随机值 -> 更新事件被压 (RCR+1) 个周期才来一次 -> 开了 OCxPE 预装载后
     *   CCR 新值迟迟不生效 -> PWM 长期停在 0%, 轮子不转而代码看着全对。
     *   必须显式清 0(与基础版 PWM.c 一致)。
     */
    TIM_TimeBaseStructure.TIM_RepetitionCounter = 0;
    TIM_TimeBaseInit(MOTOR_PWM_TIM, &TIM_TimeBaseStructure);

    /* ---- TIM1: 只初始化 CH1(右)/CH4(左) 两个真实通道 ---- */
    TIM_OCStructInit(&TIM_OCInitStructure);
    TIM_OCInitStructure.TIM_OCMode      = TIM_OCMode_PWM1;
    TIM_OCInitStructure.TIM_OutputState = TIM_OutputState_Enable;
    TIM_OCInitStructure.TIM_Pulse       = 0;
    TIM_OCInitStructure.TIM_OCPolarity  = TIM_OCPolarity_High;

    TIM_OC1Init(MOTOR_PWM_TIM, &TIM_OCInitStructure);   /* CH1 = PA8  = 右轮 */
    TIM_OC4Init(MOTOR_PWM_TIM, &TIM_OCInitStructure);   /* CH4 = PA11 = 左轮 */

    TIM_OC1PreloadConfig(MOTOR_PWM_TIM, TIM_OCPreload_Enable);
    TIM_OC4PreloadConfig(MOTOR_PWM_TIM, TIM_OCPreload_Enable);
    TIM_ARRPreloadConfig(MOTOR_PWM_TIM, ENABLE);

    /*
     * ★ TIM1 是高级定时器: 必须开主输出 MOE, 否则 CCER 里的输出使能
     *   不会真正送到引脚 —— 现象是"代码全对但轮子不转"。
     *   (基础版本 PWM.c 里 TIM_CtrlPWMOutputs(TIM1,ENABLE) 是同一件事。)
     */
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
 * v8p3: V9 速度环 raw PWM 通路 -> L298N 适配。
 * raw 满量程 MOTOR_RAW_PWM_MAX(240) 线性映射到 L298N 的 ±100 百分比。
 * 实车只用 LEFT_REAR(LF 驱动) 与 RIGHT_REAR(RR 驱动) 两个通道。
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

void Motor_SetAll(int16_t lf, int16_t lr, int16_t rf, int16_t rr){
    /* 直接填写缓存后只刷新一次 PWM, 避免重复写比较寄存器 */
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

void Motor_StopAll(void)
{
    Motor_SetAll(0, 0, 0, 0);
}

void Motor_BrakeAll(void)
{
    uint8_t i;

    /*
     * L298N 刹车: IN1 = IN2 = 1, 同时 EN 给满占空比 (两端短接制动)。
     * 此处只做一次 PWM 刷新。
     *
     * V5: 被征用的通道跳过 —— 那两根脚现在是编码器输入,
     * 拉高会破坏编码器信号。
     */
    for (i = 0; i < 4; i++) {
        motorSpeed[i] = 0;
        if ((s_dirPinExclude & Motor_DirPinsOf(i)) != 0U) {
            continue;
        }
        GPIO_SetBits(MOTOR_DIR_GPIO, motorPin[i].in1Pin);
        GPIO_SetBits(MOTOR_DIR_GPIO, motorPin[i].in2Pin);
    }

    /* TB6612 新车: 只有 CH1(右)/CH4(左) 有输出脚 */
    TIM_SetCompare1(MOTOR_PWM_TIM, s_pwmPeriod);
    TIM_SetCompare4(MOTOR_PWM_TIM, s_pwmPeriod);
}

/*
 * 右轮静态配平(可选, 默认关闭)。
 *
 * Motor.h 里的 MOTOR_RIGHT_TRIM 默认被注释掉 —— 本函数体与调用点
 * 都用 #ifdef 包住, 未启用时 Motor_Update() 与原始 v5 代码逐字节一致。
 * 启用条件/标定方法/踩过的坑见 Motor.h 的那段注释。
 *
 * 为什么放在这里而不是 Motor_SpeedToCompare() 里: 那个函数被四个通道
 * 共用, 若按调用点区分左右就得改签名; 放在 Motor_Update 里按通道号
 * 处理, 一处改动, 语义清楚。
 */
#ifdef MOTOR_RIGHT_TRIM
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
        mag = (int64_t)MOTOR_SPEED_MAX;     /* 配平后仍需夹到量程内 */
    }
    return (uint16_t)((mag * (uint32_t)s_pwmPeriod) / MOTOR_SPEED_MAX);
}
#endif

void Motor_Update(void)
{
    /*
     * TB6612 新车: 只有 CH1/CH4 有 PWM 输出脚。
     *   CH4(PA11) = 左轮 (MOTOR_LEFT_REAR)
     *   CH1(PA8)  = 右轮 (MOTOR_RIGHT_REAR)
     * CH2/CH3 无对应引脚, 不写。
     */
#ifdef MOTOR_RIGHT_TRIM
    TIM_SetCompare1(MOTOR_PWM_TIM, Motor_RightCompare(motorSpeed[MOTOR_RIGHT_REAR]));
#else
    TIM_SetCompare1(MOTOR_PWM_TIM, Motor_SpeedToCompare(motorSpeed[MOTOR_RIGHT_REAR]));
#endif
    TIM_SetCompare4(MOTOR_PWM_TIM, Motor_SpeedToCompare(motorSpeed[MOTOR_LEFT_REAR]));
}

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
    /* 注意上限必须是 0xFFFF: 若夹到 0x10000, 转成 uint16_t 会变成 0,
     * 导致 s_pwmPeriod - 1 回绕成 0xFFFF、占空比恒为 0, PWM 静默失效。 */
    if (period > MOTOR_PWM_PERIOD_MAX) {
        period = MOTOR_PWM_PERIOD_MAX;
    }

    s_pwmPeriod = (uint16_t)period;
    /* 记录实际生效的频率(可能因取整或夹取而与请求值略有出入) */
    s_pwmFreqHz = MOTOR_TIM_CLK_HZ / (uint32_t)s_pwmPeriod;

    /* 先停计数器再改周期, 避免中途出现异常占空比 */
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

void Motor_EmergencyStop(void)
{
    /*
     * 纯寄存器操作, 不依赖标准库函数与全局状态初始化,
     * 因此可以在 HardFault 等异常上下文里直接调用。
     *
     * 顺序: 先切断 PWM 输出, 再断开 H 桥方向线, 最后停计数器。
     *
     * V5: 方向线只清"真正属于本层"的那些脚。被编码器征用的 PA0/PA1/PA6/PA7
     * 不能写 —— 紧急停车宁可少写两根线, 也不能把编码器输入脚拉低
     * (那会让正在跑的里程在最后一刻跳变, 影响事后复盘)。
     */
    MOTOR_PWM_TIM->CCER = 0;                    /* 关闭 4 路输出使能 */
    MOTOR_PWM_TIM->CR1  = 0;                    /* 停计数器 */
    /* TB6612 新车: TIM1 是高级定时器, 还要清 BDTR.MOE 才彻底切断输出 */
    MOTOR_PWM_TIM->BDTR &= ~((uint16_t)0x8000U);   /* MOE=0 */
    /* PB12~PB15 中属于本层的部分拉低 -> 滑行 */
    MOTOR_DIR_GPIO->BRR = (uint16_t)(MOTOR_DIR_BRR_MASK & (uint16_t)~s_dirPinExclude);
}
