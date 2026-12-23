#include "Encoder.h"

/*
 * 正交编码器读取层实现 (TIM2/TIM3 硬件编码器模式)
 * =================================================================
 * 这一层只回答一个问题: "从上个周期到现在, 每个轮子转了几个计数"。
 * 它不换算距离(那是 Odometer 的事), 不控制电机(那是 Drive/Motor 的事),
 * 也不做滤波平滑(平滑会引入相位滞后, 而里程判据要的是"真实已走距离")。
 *
 * 三个最容易写错、且错了极难查的地方, 先写在最前面:
 *
 *   1) 增量必须用"无符号相减再转有符号"算:
 *          (int16_t)(uint16_t)(now - last)
 *      而不是 (int16_t)now - (int16_t)last。
 *      16 位计数器 65535 -> 0 的回绕, 正确结果是 +1; 后者会算出 -65535,
 *      再被当成"物理上不可能的毛刺"整段丢掉 —— 表现是"每 10 秒(满速
 *      65.5 秒左右一次, 低速更久)车突然丢一小段里程", 而且只在特定速度
 *      下复现, 现场几乎不可能靠肉眼抓到。
 *
 *   2) 增量是**缓存**, 不是"读一次就清零的队列"。
 *      Drive 层要读它(轮速环), 串口要读它(enc= 字段), 直角弯层也可能读。
 *      若设计成读一次清零, 谁先读谁拿到数, 后读的永远读到 0 ——
 *      症状是"串口 enc= 一直是 0, 但车确实在跑", 或者"某个功能时好时坏,
 *      取决于调用顺序"。所以唯一推进状态的地方只有 Encoder_Update()。
 *
 *   3) 毛刺必须挡在累加之前, 但**不能一次毛刺就永久判死**。
 *      编码器线松/电机换向火花会产出远超物理上限的跳变。挡掉是对的
 *      (毛刺被计进里程 = 车以为到了拐角, 提前转, 转完偏出赛道);
 *      但若一次毛刺之后健康状态再也不恢复, 这一局就永久退化成 V4 的
 *      时间控制 —— 相当于整个 V5 白做。所以有"连续 N 个正常周期后自愈"。
 *
 * =================================================================
 * 为什么单周期上限是 200 计数
 *
 *   JGB37-520 (6V 300rpm, 1:30) + 四倍频: 输出轴一圈 1320 计数。
 *   满速 300rpm = 5 转/秒 -> 6600 计数/秒; 5ms 控制周期即 33 计数。
 *   留约 3 倍余量取 200: 正常跑车永远够用, 而线松时那种"跳几百上千"
 *   的毛刺一定超过。取太小(如 50)会在满速 + 主循环抖动时误杀真计数;
 *   取太大(如 3000)则挡不住毛刺, 等于没做。
 *
 * =================================================================
 * 方向约定
 *
 *   车轮向前滚 -> delta > 0。某一侧实车相反时, 只改 Encoder.h 里的
 *   ENC_LEFT_INVERT / ENC_RIGHT_INVERT, **不要动这里的任何计算**。
 *   计算里若也掺一个取反, 两处一叠加就变回原样, 且下一个改代码的人
 *   完全看不出符号到底翻了几次。
 * =================================================================
 */

/* ============ 0. 主机端测试的硬件替换点 ============ */

/*
 * 主机端单元测试没有 TIM2/TIM3, 也没有真实的标准外设库。
 * 这里只把"定时器指针"和四个库函数(编码器配置/读写计数器)换成测试提供的
 * 桩, 其余**全部是生产代码本身** —— 包括毛刺判据、回绕处理、健康自愈。
 * 这样测出来的行为就是固件的行为, 不是另写一份逻辑。
 *
 * 为什么替换点选在"定时器指针 + 库函数"这一层, 而不是把整个
 * Encoder_Update 用 #ifdef 拆成两份: 拆两份意味着测试跑的是另一份代码,
 * 那份代码永远不会上实车 —— 测试就变成了自我安慰。
 *
 * 编译测试时加 -DENC_HOST_TEST, 并在测试文件里提供:
 *   TIM_TypeDef test_tim2, test_tim3;
 *   void TIM_EncoderInterfaceConfig(...); void TIM_SetCounter(...);
 *   uint16_t TIM_GetCounter(...); void TIM_TimeBaseInit(...);
 *   void GPIO_Init(...); void RCC_APB1PeriphClockCmd(...);
 *   void RCC_APB2PeriphClockCmd(...); void TIM_Cmd(...);
 */
#ifdef ENC_HOST_TEST

extern TIM_TypeDef test_tim2;
extern TIM_TypeDef test_tim3;

#define ENC_TIM_LEFT    (&test_tim2)
#define ENC_TIM_RIGHT   (&test_tim3)

/* 主机端替换头里没有这几个符号, 这里给出与标准库一致的取值 */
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

/* 被测代码用到的库函数原型 (测试文件提供实现, 只记录与返回) */
void     TIM_EncoderInterfaceConfig(TIM_TypeDef *TIMx, uint16_t TIM_EncoderMode,
                                    uint16_t TIM_IC1Polarity, uint16_t TIM_IC2Polarity);
void     TIM_SetCounter(TIM_TypeDef *TIMx, uint16_t Counter);
uint16_t TIM_GetCounter(TIM_TypeDef *TIMx);

#else  /* 固件版 */

/*
 * TB6612 新车(2026-12-15):
 *   左编码器 = TIM4_CH1/CH2 (PB6/PB7, 默认映射)
 *   右编码器 = TIM3_CH1/CH2 (PA6/PA7, 默认映射)
 * Tick.c 的微秒时基已挪到 TIM2, 故左编码器从 TIM2 改到 TIM4。
 */
#define ENC_TIM_LEFT    TIM4
#define ENC_TIM_RIGHT   TIM3

#endif /* ENC_HOST_TEST */

/*
 * ===== 引脚落点 (主机端测试也要用, 所以放在 ENC_HOST_TEST 之外) =====
 *
 * 左编码器位置由 BOARD_LEFT_ENC_REMAP 决定 (v8p6 新增):
 *   0 -> PA0/PA1 (默认映射, 已被 12V 打穿, 仅 A/B 对照)
 *   1 -> PA15/PB3 (TIM2 部分重映射1; 当前接线, 默认)
 * 右编码器位置由 BOARD_RIGHT_ENC_REMAP 决定:
 *   0 -> PA6/PA7 (原接线, TIM3 默认映射)
 *   1 -> PB4/PB5 (TIM3 部分重映射; PA6 硬件损坏后的替代方案)
 *
 * 主机端桩头也提供 GPIOA/GPIOB 与 RCC_APB2Periph_GPIOx 符号, 因此
 * 这段在两种构建下都能编过 —— 好处是"引脚落点"本身可被单元测试断言,
 * 而不是只存在于一份永远不上实车的 #ifdef 分支里。
 */
/*
 * ===== TB6612 新车: 左右编码器都用默认映射, 不走重映射 =====
 *   左: TIM4_CH1/CH2 = PB6/PB7 (GPIOB)
 *   右: TIM3_CH1/CH2 = PA6/PA7 (GPIOA)
 * 老车的重映射(左 PA15/PB3、右 PB4/PB5)在新车上会抢 IMU 的 PB3/PB4,
 * 故 BoardPins.h 里两个 REMAP 宏已置 0, 下面的 #if 恒走 else 分支。
 */
#define ENC_LEFT_GPIO       GPIOB
#define ENC_LEFT_GPIO_CLK   RCC_APB2Periph_GPIOB
#define ENC_LEFT_PINS       ((uint16_t)(GPIO_Pin_6 | GPIO_Pin_7))

#define ENC_RIGHT_GPIO      GPIOA
#define ENC_RIGHT_GPIO_CLK  RCC_APB2Periph_GPIOA
#define ENC_RIGHT_PINS      ((uint16_t)(GPIO_Pin_6 | GPIO_Pin_7))

/* ============ 1. 参数 ============ */

/*
 * 单周期增量上限(计数)。超过就判毛刺, 该增量不累加。
 * 默认值在 Encoder.h(2026-11-09 移过去, 让单元测试能用 -D 覆盖)。
 * 实车默认 450: 减速比由 30 改成 22 后每 5ms 计数变成
 * 33*(30/22)=45 个, 取 10 倍余量, 宁可漏计也不误判(误判会丢整段
 * 里程, 表现为 APPROACH 走不到目标 -> 直角弯卡死)。
 */
#ifndef ENC_GLITCH_COUNTS
#define ENC_GLITCH_COUNTS           450
#endif

/*
 * 连续多少个"正常周期"后重新标记健康。20 x 5ms = 100ms。
 *
 * 为什么是 100ms 而不是 1 拍: 毛刺往往成串出现(接插件半接触时
 * 会连着抖几拍)。只看 1 拍就恢复, 会在毛刺串中间反复翻转健康状态,
 * 让 Odometer 的降级判定跟着抖; 100ms 足够跳出大多数抖动串,
 * 又短到司机察觉不到"车退化了一阵子"。
 */
#define ENC_HEALTH_RECOVER_PERIODS  20

/*
 * 连续多少拍都判毛刺就强制重对齐基准。
 *
 * 为什么需要这个(契约里没写, 但**没有它健康状态是恢复不了的**):
 * 硬件定时器的计数是"累加"的 —— 一次线松抖动跳了 +800, CNT 就永久
 * 多了 800, 不会自己退回去。若严格按"毛刺不更新 last"执行, 下一拍
 * 算出的增量是 800+33, 还是毛刺; 再下一拍 833+33 ... 要等 CNT 自己
 * 绕满 65536 才能回到小增量, 满速也要 10 秒。这 10 秒里车一直在用
 * 时间控制, 而且如果抖动又来一次就永远出不来。
 *
 * 所以: 抖动偶发(1~3 拍)时坚持"不更新 last"(这样跳出去又跳回来的
 * 瞬时尖峰不会把基准带歪), 连到第 4 拍说明基准本身已经不可信了,
 * 干脆扔掉这一段重新对齐 —— 丢掉最多 4 拍(20ms)的里程, 换来能恢复。
 */
#define ENC_GLITCH_RESYNC_PERIODS   4

/* ============ 2. 内部状态 ============ */

typedef struct {
    uint16_t lastCnt;     /* 上次采样到的硬件 CNT */
    int16_t  delta;       /* 本周期增量(已按 INVERT 翻转符号), 缓存 */
    int32_t  total;       /* 自 Reset 起的累计计数 */
    uint8_t  glitchRun;   /* 该侧连续被判为毛刺的周期数 */
} EncSideState;

static EncSideState s_enc[2];

static uint16_t s_glitchCount = 0U;   /* 累计丢弃次数, 供串口观察 */
static uint8_t  s_healthy     = 0U;   /* 0 = 不可信, 上层会退回时间控制 */
static uint8_t  s_goodStreak  = 0U;   /* 连续正常周期数, 攒够就恢复健康 */
static uint8_t  s_inited      = 0U;   /* 没 Init 过时所有接口必须安静返回 0 */

/* ============ 3. 内部工具 ============ */

/*
 * 给编码器输入加数字滤波。
 *
 * 为什么需要: JGB37-520 的霍尔输出和电机电刷在同一根 6 芯排线上,
 * 换向火花会往 A/B 相上耦合窄脉冲。硬件定时器每个 f_DTS 采样一次边沿,
 * 一个几十纳秒的窄脉冲就足以让它多计一个数 —— 这种 ±1 的噪声逃得过
 * 200 计数的毛刺门限, 但会持续污染里程。
 *
 * 取值 0b1111: 采样时钟 f_DTS/32, 连续 8 个采样一致才认边沿。
 * 72MHz 下约 3.5us 的确认窗口, 而满速时相邻边沿间隔
 * (1/(6600*2) ≈ 76us)远大于它, 因此不会吃掉真计数。
 *
 * 只在固件版编译: 主机端测试的 TIM_TypeDef 是精简结构, 没有 CCMR1 的
 * 位定义。这段是纯寄存器配置, 主机端也验证不了(见交付报告的盲区)。
 */
#ifndef ENC_HOST_TEST
static void Encoder_SetInputFilter(TIM_TypeDef *tim)
{
    /* CCMR1.IC1F[7:4] = CCMR1.IC2F[15:12] = 0b1111 */
    tim->CCMR1 |= (uint32_t)((0x0FU << 4) | (0x0FU << 12));
}
#endif

/*
 * ===== 右编码器改走 TIM3 部分重映射 (PB4/PB5) =====
 *
 * 三件事必须按这个顺序做, 顺序反了任何一步都不生效:
 *
 *   1) 开 AFIO 时钟。MAPR 寄存器挂在 AFIO 上, 不开时钟时写进去
 *      会被硬件静默丢弃 —— 表现是"重映射代码明明执行了, 引脚却
 *      还是默认的 PA6/PA7", 极难查。
 *   2) 关 JTAG-DP 保留 SW-DP。PB4 复位后是 NJTRST(JTAG 专用)。
 *      不关 JTAG, PB4 就还是调试口的复用功能, GPIO 配不进去。
 *      用 JTAGDisable 而不是 SWJ_Disable: 后者会连 SWD 一起关掉,
 *      板子从此连不上, 只能靠上电瞬间的 ISP 抢救。
 *   3) 打开 TIM3 部分重映射。
 *
 * 主机端测试也走这个函数(桩只记录参数), 这样"到底有没有开重映射"
 * 本身也是可测的, 而不是埋在一块 #ifndef ENC_HOST_TEST 里谁都不知道。
 */
void Encoder_ConfigRemap(void)
{
#if ((ENC_RIGHT_PARTIAL_REMAP != 0) || (ENC_LEFT_PARTIAL_REMAP != 0))
    uint32_t mapr;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_AFIO, ENABLE);

    /*
     * 为什么直接写 AFIO->MAPR 而不用 GPIO_PinRemapConfig():
     *
     * 本工程库里的 GPIO_PinRemapConfig 对"非 SWJ 类重映射"走这条分支:
     *     tmpreg &= ~(tmp << shift);
     *     tmpreg |= ~DBGAFR_SWJCFG_MASK;     // ~0xF0FFFFFF = 0x0F000000
     * 也就是把 AFIO_MAPR 的 bit27..24 全部写成 1。而 SWJ_CFG 正好是
     * bit26..24, 写 111 = "Full SWJ Disabled (JTAG-DP + SW-DP)" ——
     * 那会把 SWD 一起关掉, 板子烧一次就再也连不上。
     *
     * 这个副作用在标准库里是否被别的写法抵消, 取决于库版本, 不值得赌。
     * 直接读改写, 位域与掩码都写死在眼前, 是唯一能确定的方式:
     *   SWJ_CFG[26:24] = 010  -> 关 JTAG-DP, 保留 SW-DP(PA13/PA14)
     *   TIM3_REMAP[11:10] = 10 -> 部分重映射 CH1->PB4, CH2->PB5 (右编码器)
     *   TIM2_REMAP[9:8]   = 01 -> 部分重映射 CH1->PA15, CH2->PB3 (左编码器)
     *
     * 注意 SWJ_CFG 是"只写"域, 读回恒为 0, 所以读改写不会丢失既有配置。
     * PA15=JTDI / PB3=JTDO 也是 JTAG 脚, 关 JTAG 后才能给 TIM2 用 ——
     * 这一关正好和右编码器共用(SWJ_CFG 同一个位), 一次写完两路都生效。
     */
    /*
     * ★ 必须"一次写完", 不能分两次读改写。
     *
     * 因为 SWJ_CFG[26:24] 是**只写域, 读回恒为 0**。若分两步:
     *   第一次写把 SWJ_CFG 设成 010 (关 JTAG);
     *   第二次读 MAPR 读回 SWJ_CFG=000, 再写回去 -> 等于把 JTAG 又打开了,
     *   PB4 立刻变回 NJTRST, 重映射静默失效。
     * 这种 bug 现象是"代码明明执行了、引脚却没换", 极难查。
     */
    mapr  = AFIO->MAPR;
    mapr &= ~((0x7UL << 24) | (0x3UL << 10) | (0x3UL << 8));  /* 清 SWJ_CFG / TIM3 / TIM2 */
    mapr |=  (0x2UL << 24);                     /* SWJ_CFG=010: 关 JTAG, 留 SWD */
#if (ENC_RIGHT_PARTIAL_REMAP != 0)
    mapr |=  (0x2UL << 10);                     /* TIM3_REMAP=10: PB4/PB5 (右编码器) */
#endif
#if (ENC_LEFT_PARTIAL_REMAP != 0)
    mapr |=  (0x1UL << 8);                      /* TIM2_REMAP=01: PA15/PB3 (左编码器) */
#endif
    AFIO->MAPR = mapr;                          /* 一次性写入 */
#endif
}

/* 限幅: 增量是 int16, 但阈值比较用 32 位做, 避免边界上出现意外的回绕 */
static uint8_t Encoder_IsGlitch(int32_t d)
{
    return ((d > (int32_t)ENC_GLITCH_COUNTS) ||
            (d < -(int32_t)ENC_GLITCH_COUNTS)) ? 1U : 0U;
}

/* ============ 4. 对外接口 ============ */

void Encoder_Init(void)
{
    GPIO_InitTypeDef        gpio;
    TIM_TimeBaseInitTypeDef tb;

    /*
     * 时钟: TIM4/TIM3 挂 APB1, 左编码器在 GPIOB、右在 GPIOA (均 APB2)。
     * 两个都使能, 重复调用只是把同一位再置 1, 硬件上是无副作用的。
     */
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM4 | RCC_APB1Periph_TIM3, ENABLE);
    RCC_APB2PeriphClockCmd(ENC_LEFT_GPIO_CLK | ENC_RIGHT_GPIO_CLK, ENABLE);

    /*
     * TB6612 新车: 左右编码器都用默认映射, 不需要 AFIO 重映射。
     * 但 PB3/PB4 是 IMU 的软件 I2C 脚(JTAG 脚), 关 JTAG 保留 SWD 这一步
     * 已移到 Imu_Init() 里统一做(见 Imu.c imu_pin_init), 这里不再碰 AFIO。
     */
    /* Encoder_ConfigRemap();  已禁用: 新车无重映射 */

    /*
     * 上拉输入(GPIO_Mode_IPU)。
     *
     * 为什么不用浮空输入: 编码器若是开漏输出(不少霍尔件是), 或者
     * 线缆中途断开, 浮空脚会被电机噪声拉到任意电平, 定时器就会一直
     * "看见边沿" —— 计数值疯涨, 而且看起来像编码器坏了。
     * 上拉不能解决断线, 但至少让断线时读到的是一条安静的高电平,
     * 现象变成"计数不动"(好查) 而不是"计数乱跳"(难查)。
     *
     * 注意: 这里只管 4 根输入脚。PA0~PA7 里另外的脚归 Motor 层,
     * 由 Drive_Init() 里的 Motor_ExcludeDirPins() 保证不被它抢走。
     */
    gpio.GPIO_Mode  = GPIO_Mode_IPU;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;

    /* TB6612 新车: 左 PB6/PB7(GPIOB), 右 PA6/PA7(GPIOA), 各一次 GPIO_Init */
    gpio.GPIO_Pin   = ENC_LEFT_PINS;
    GPIO_Init(ENC_LEFT_GPIO, &gpio);

    gpio.GPIO_Pin   = ENC_RIGHT_PINS;
    GPIO_Init(ENC_RIGHT_GPIO, &gpio);

    /*
     * 时基: PSC=0 (72MHz 全速计数), ARR=0xFFFF (16 位满量程)。
     *
     * 为什么 ARR 必须是满量程: 编码器模式下计数器就是个"可逆计数器",
     * ARR 决定它在哪儿回绕。取小了(比如 999)会频繁回绕, 虽然增量算法
     * 能处理回绕, 但一旦单周期真增量超过半个量程就分不清方向了;
     * 满量程把这种可能性推到 32768 计数/周期(≈16 米/秒), 远超物理极限。
     */
    tb.TIM_Prescaler     = 0U;
    tb.TIM_Period        = 0xFFFFU;
    tb.TIM_ClockDivision = TIM_CKD_DIV1;
    tb.TIM_CounterMode   = TIM_CounterMode_Up;      /* 编码器模式下本字段被硬件忽略 */
    TIM_TimeBaseInit(ENC_TIM_LEFT, &tb);
    TIM_TimeBaseInit(ENC_TIM_RIGHT, &tb);

    /*
     * TI12 = 两个通道都参与计数 = 四倍频。
     * 只配 TI1 是两倍频, 计数会少一半 —— 里程随之虚减一半,
     * 而"少一半"这种系统性偏差在串口上看着一切正常(手转一圈就是 660),
     * 只有拿尺子量 2 米才发现, 所以这条不能凭记忆写。
     *
     * 两相都配上升沿极性: 极性的作用是"哪个边沿算一次", 不影响方向
     * (方向由两相的先后顺序决定, 是硬件自动判断的)。
     */
    TIM_EncoderInterfaceConfig(ENC_TIM_LEFT, TIM_EncoderMode_TI12,
                               TIM_ICPolarity_Rising, TIM_ICPolarity_Rising);
    TIM_EncoderInterfaceConfig(ENC_TIM_RIGHT, TIM_EncoderMode_TI12,
                               TIM_ICPolarity_Rising, TIM_ICPolarity_Rising);

#ifndef ENC_HOST_TEST
    Encoder_SetInputFilter(ENC_TIM_LEFT);
    Encoder_SetInputFilter(ENC_TIM_RIGHT);
#endif

    /*
     * 清计数器再开。顺序不能反: 先 TIM_Cmd(ENABLE) 再 SetCounter(0)
     * 会在两次调用之间漏掉几个计数(此时车可能正在动), 那几个计数
     * 就变成"上电第一次 Update 里凭空多出来的增量"。
     */
    TIM_SetCounter(ENC_TIM_LEFT, 0U);
    TIM_SetCounter(ENC_TIM_RIGHT, 0U);
    TIM_Cmd(ENC_TIM_LEFT, ENABLE);
    TIM_Cmd(ENC_TIM_RIGHT, ENABLE);

    /*
     * 软件状态复位。为什么 Init 里要显式清健康/毛刺计数:
     * Encoder_Reset() 按契约只清"累计量与缓存增量", 不动健康状态 ——
     * 这样跑车中途 Reset(比如换场地重新开始)不会把已有的毛刺记录抹掉。
     * 但 Init 是"从头开始", 必须把毛刺计数与健康位也归零,
     * 否则上电第一次 IsHealthy() 会继承一个随机值。
     */
    s_inited      = 1U;
    s_healthy     = 1U;
    s_goodStreak  = 0U;
    s_glitchCount = 0U;

    Encoder_Reset();
}

void Encoder_Update(void)
{
    uint8_t side;
    uint8_t glitched = 0U;

    /* 没初始化就什么都不做: 上层可能在 Init 之前就先上报一次状态行 */
    if (!s_inited) {
        return;
    }

    for (side = 0U; side < 2U; side++) {
        TIM_TypeDef *tim = (side == (uint8_t)ENC_LEFT) ? ENC_TIM_LEFT : ENC_TIM_RIGHT;
        uint16_t nowCnt;
        int32_t  d;

        nowCnt = (uint16_t)TIM_GetCounter(tim);

        /*
         * ===== 回绕安全的关键一行 =====
         * 先把两个 16 位数在**无符号**域相减(结果按 16 位取模),
         * 再转成 int16_t 解释成"带方向的增量"。
         * 65530 -> 5 得到 (uint16_t)11 -> +11, 正确;
         * 5 -> 65530 得到 (uint16_t)0xFFEB -> -21, 也正确。
         *
         * 若写成 (int16_t)now - (int16_t)last: 5 - (-6) = 11 看着也对,
         * 但 65530 -> 5 会算成 5 - 65530 = -65525, 完全错。
         */
        d = (int32_t)(int16_t)(uint16_t)(nowCnt - s_enc[side].lastCnt);

        if (Encoder_IsGlitch(d)) {
            /*
             * ---- 毛刺分支 ----
             * 三件事必须同时做到, 少一件都留坑:
             *   a) 该增量**不进** total (否则里程虚增, 车提前转弯);
             *   b) 本周期 delta 报 0 (否则 Drive/串口看到的是一个假速度);
             *   c) 默认**不更新** lastCnt —— 这样"跳出去又跳回来"的
             *      瞬时尖峰不会把基准带歪, 下一拍还能算出正确的增量。
             *
             * 例外是 c) 的兜底: 连到第 ENC_GLITCH_RESYNC_PERIODS 拍,
             * 说明这不是瞬时尖峰而是基准已经错了, 重新对齐(见宏的注释)。
             */
            s_enc[side].delta = 0;
            glitched = 1U;

            if (s_glitchCount < 0xFFFFU) {
                s_glitchCount++;
            }
            if (s_enc[side].glitchRun < 0xFFU) {
                s_enc[side].glitchRun++;
            }
            if (s_enc[side].glitchRun >= (uint8_t)ENC_GLITCH_RESYNC_PERIODS) {
                s_enc[side].lastCnt   = nowCnt;   /* 重新对齐, 丢掉这一段 */
                s_enc[side].glitchRun = 0U;
            }
        } else {
            int32_t signedDelta = d;

            /*
             * 方向翻转放在"已经确认是有效增量"之后、累加之前。
             * 为什么不放在最前面: 阈值判据看的是幅值, 翻不翻符号结果一样,
             * 但放在这里能保证 total/delta 用的是同一个符号约定, 不会出现
             * "total 累加了翻转前的值、delta 报的是翻转后的值"。
             */
            if (side == (uint8_t)ENC_LEFT) {
#if (ENC_LEFT_INVERT)
                signedDelta = -signedDelta;
#endif
            } else {
#if (ENC_RIGHT_INVERT)
                signedDelta = -signedDelta;
#endif
            }

            s_enc[side].lastCnt   = nowCnt;   /* 只有正常周期才推进基准 */
            s_enc[side].delta     = (int16_t)signedDelta;
            s_enc[side].total    += signedDelta;
            s_enc[side].glitchRun = 0U;
        }
    }

    /*
     * 健康状态: 任一侧毛刺 -> 立刻判不健康; 之后要连续 ENC_HEALTH_RECOVER_PERIODS
     * 个"两侧都没有毛刺"的周期才恢复。
     *
     * 注意"正常周期"的定义里包含"车停着没动"(delta=0): 停着不是故障。
     * 编码器彻底断线(计数恒 0)这种情况这里看不出来 —— 那是 Odometer 的
     * 停滞检测负责的, 本层只负责"跳变异常"。
     */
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
    /*
     * 只读缓存, **绝不清零**。
     * 调用顺序不受约束: Drive 先读、串口后读, 两边拿到的是同一份数据。
     */
    if ((!s_inited) || (side > (uint8_t)ENC_RIGHT)) {
        return 0;
    }
    return s_enc[side].delta;
}

int32_t Encoder_GetTotal(uint8_t side)
{
    /* 累计量: 只由 Encoder_Update() 推进, 反复读不改变任何东西 */
    if ((!s_inited) || (side > (uint8_t)ENC_RIGHT)) {
        return 0;
    }
    return s_enc[side].total;
}

uint16_t Encoder_ReadRawCount(uint8_t side)
{
    /*
     * 纯读硬件 CNT, 没有任何副作用: 不清零、不推进 s_enc 缓存。
     * 定时器映射只在这里用 ENC_TIM_LEFT/ENC_TIM_RIGHT 决定,
     * 上层(SpeedLoop)不再出现 TIM2/TIM3/TIM4 字样。
     */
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

    /*
     * 基准要重新对齐到"当前"硬件计数, 而不是简单地置 0。
     *
     * 为什么: 若只把 lastCnt 清 0, 下一次 Update 会把"上电到现在的全部计数"
     * 当成一个周期的增量算进来 —— 那个数远超 200, 会被判毛刺(白丢一段),
     * 或者刚好在 200 以内就被当成真实位移(里程凭空多一截)。
     * 读一次 CNT 只是读寄存器, 不清硬件计数器(契约要求), 没有副作用。
     */
    if (s_inited) {
        s_enc[ENC_LEFT].lastCnt  = (uint16_t)TIM_GetCounter(ENC_TIM_LEFT);
        s_enc[ENC_RIGHT].lastCnt = (uint16_t)TIM_GetCounter(ENC_TIM_RIGHT);
    }

    /*
     * 故意不清 s_glitchCount / s_healthy / s_goodStreak:
     * 契约把 Reset 定义为"清零累计量", 毛刺历史属于诊断信息,
     * 换场地重来时保留它, 现场才能回答"这一局到底抖了多少次"。
     * 从零开始的那次 Reset 在 Encoder_Init() 里已经显式清过。
     */
}

uint8_t Encoder_IsHealthy(void)
{
    if (!s_inited) {
        return 0U;      /* 没初始化 = 没有任何可信数据, 不是"健康" */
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
