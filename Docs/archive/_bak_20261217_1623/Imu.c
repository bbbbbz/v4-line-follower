#include "Imu.h"
#include "Tick.h"

/*
 * MPU6050 驱动实现 (软件 I2C + 偏航角积分)
 * ==================================================================
 * 分层结构 (为什么这么分):
 *
 *   ┌─────────────────────────────────────────────┐
 *   │ 器件层: 探测/配置/积分/离线降级              │  <- 业务逻辑, 与硬件无关
 *   ├─────────────────────────────────────────────┤
 *   │ 协议层: 寄存器读写 (I2C 事务)                │  <- 只关心"读到了什么"
 *   ├─────────────────────────────────────────────┤
 *   │ 时序层: 起始/停止/写字节/读字节/ACK          │  <- 只关心总线波形
 *   ├─────────────────────────────────────────────┤
 *   │ 引脚层: PA11/PA12 电平操作                   │  <- 唯一碰寄存器的地方
 *   └─────────────────────────────────────────────┘
 *
 * 这样分不是为了"好看", 是因为主机端单元测试要能测器件层(探测顺序、
 * 积分数学、离线降级), 又不能真的接一块 MPU6050。分层之后, 测试只要
 * 替换最底下的引脚层(给一个"模拟从机"), 上面三层全是**生产代码本身**,
 * 测出来的行为就是固件的行为, 不是另写一份逻辑。
 *
 * 引脚层的替换通过 IMU_HOST_TEST 宏实现:
 *   - 固件编译(默认): imu_pin_* 直接写 GPIOA 寄存器
 *   - 测试编译(-DIMU_HOST_TEST): imu_pin_* 是 extern 声明, 由测试文件提供
 * 生产代码里只有这一处 #ifdef, 不影响可读性。
 */

/* ==================== 1. 引脚与延时 ==================== */

/*
 * ===== TB6612 新车 (2026-12-15): MPU6050 软件 I2C 引脚 PA11/PA12 -> PB3/PB4 =====
 * 原理图 P4: SCL=PB4, SDA=PB3, VCC=5V。
 * PB3=JTDO / PB4=NJTRST 是 JTAG 专用脚, 必须关 JTAG 保留 SWD 才能当 GPIO 用,
 * 在 imu_pin_init() 里用 GPIO_PinRemapConfig(GPIO_Remap_SWJ_JTAGDisable) 实现。
 * 注意: PA11/PA12 在新车分别是左轮 PWM(TIM1_CH4) 和传感器 OUT, 已不能给 I2C 用。
 */
#define IMU_SDA_PORT        GPIOB
#define IMU_SCL_PORT        GPIOB
#define IMU_SDA_PIN         GPIO_Pin_3
#define IMU_SCL_PIN         GPIO_Pin_4

/*
 * 软件 I2C 的半周期延时。
 *
 * 为什么要延时: STM32@72MHz 的 GPIO 翻转是纳秒级, 若不加延时, SCL 的
 * 高电平时间可能只有几十纳秒 —— MPU6050 手册要求 SCL 高/低电平各 >=
 * 1.3us (标准模式 100kHz)。不加延时不是"更快", 是**从机根本认不到**。
 *
 * 取值: 每个半周期约 2us(用 Tick_DelayUs), 对应约 250kHz 时钟。
 * 比标准 100kHz 快一点是安全的: 本工程总线只有这一个从机、线也很短,
 * 而且 2us > 1.3us 的最小高电平要求。为什么不更快: 软 I2C 的读回
 * 时序需要从机有足够时间把 SDA 拉低, 再快就可能读到错误电平。
 */
#define IMU_HALF_PERIOD_US  2U

/* 等待从机释放 SCL (时钟延展) 的最长时间, 单位: 半周期循环次数 */
#define IMU_SCL_STRETCH_MAX 50U

/* 总线死锁恢复时发送的时钟脉冲数 (一个字节 + ACK = 9 个) */
#define IMU_BUS_RECOVER_CLKS 9U

#ifndef IMU_HOST_TEST
/*
 * ---- 引脚层 (固件版) ----
 * 所有总线操作都是"开漏 + 上拉": 写 0 = 拉低, 写 1 = 释放(由上拉拉高)。
 * 用开漏而不是推挽, 是因为 I2C 是多主多从的线与总线, 推挽输出高电平
 * 会和从机拉低直接对冲(短路), 而且读回时无法知道从机是否在拉低。
 */

static void imu_pin_scl_write(uint8_t level)
{
    if (level) {
        GPIO_SetBits(IMU_SCL_PORT, IMU_SCL_PIN);
    } else {
        GPIO_ResetBits(IMU_SCL_PORT, IMU_SCL_PIN);
    }
}

static void imu_pin_sda_write(uint8_t level)
{
    if (level) {
        GPIO_SetBits(IMU_SDA_PORT, IMU_SDA_PIN);
    } else {
        GPIO_ResetBits(IMU_SDA_PORT, IMU_SDA_PIN);
    }
}

/* 读 SDA 实际电平: 从机拉低时读回 0, 释放时被上拉拉高读回 1 */
static uint8_t imu_pin_sda_read(void)
{
    return (GPIO_ReadInputDataBit(IMU_SDA_PORT, IMU_SDA_PIN) != 0) ? 1U : 0U;
}

static uint8_t imu_pin_scl_read(void)
{
    return (GPIO_ReadInputDataBit(IMU_SCL_PORT, IMU_SCL_PIN) != 0) ? 1U : 0U;
}

static void imu_pin_init(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB | RCC_APB2Periph_AFIO, ENABLE);

    /*
     * ★ PB3/PB4 复位后是 JTAG 脚(JTDO/NJTRST), 不关 JTAG 就配不成开漏输出。
     *   用 JTAGDisable 只关 JTAG-DP、保留 SW-DP(PA13/PA14), 调试器仍可用。
     *   千万别用 SWJ_Disable(连 SWD 一起关) —— 那样烧一次就再也连不上。
     *   (基础版本 MyI2C.c 第 34-35 行是同样的写法。)
     */
    GPIO_PinRemapConfig(GPIO_Remap_SWJ_JTAGDisable, ENABLE);

    /*
     * 开漏输出(GPIO_Mode_Out_OD): 既能主动拉低, 也能释放让上拉拉高,
     * 同时还能通过 IDR 读回真实电平 —— I2C 需要的三件事一次满足。
     * 若用推挽输出, 读 IDR 读到的是"我们想输出的值", 不是总线实际值,
     * 那样永远收不到 ACK。
     */
    GPIO_InitStructure.GPIO_Pin   = IMU_SDA_PIN | IMU_SCL_PIN;
    GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_Out_OD;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(IMU_SDA_PORT, &GPIO_InitStructure);

    /* 空闲态: 两根线都释放为高 */
    imu_pin_sda_write(1U);
    imu_pin_scl_write(1U);
}

static void imu_delay_half(void)
{
    Tick_DelayUs(IMU_HALF_PERIOD_US);
}

#else  /* IMU_HOST_TEST */

/* 主机测试只替换协议层, 引脚层与时序层整段不参与编译 */

#endif /* IMU_HOST_TEST */

#ifndef IMU_HOST_TEST

/* ==================== 2. 时序层 ==================== */

/*
 * 释放 SCL 并等待它真的变高。
 *
 * 为什么必须等: I2C 从机可以做"时钟延展" —— 它处理不过来时会把 SCL
 * 按住不放, 主机必须等它释放才能继续。不等就直接走下一步, 从机会
 * 丢掉整个事务, 表现成"偶发读不到数据", 极难查。
 * 同时这里兼作超时: 若 SCL 一直被拉低(总线死锁/上拉缺失), 不能死等。
 */
static void imu_scl_release_and_wait(void)
{
    uint16_t guard = 0U;

    imu_pin_scl_write(1U);
    imu_delay_half();
    while ((imu_pin_scl_read() == 0U) && (guard < IMU_SCL_STRETCH_MAX)) {
        guard++;
        imu_delay_half();
    }
}

static void imu_i2c_start(void)
{
    /* 起始条件: SCL 高期间 SDA 由高变低 */
    imu_pin_sda_write(1U);
    imu_scl_release_and_wait();
    imu_pin_sda_write(0U);
    imu_delay_half();
    imu_pin_scl_write(0U);
    imu_delay_half();
}

static void imu_i2c_stop(void)
{
    /* 停止条件: SCL 高期间 SDA 由低变高 */
    imu_pin_sda_write(0U);
    imu_delay_half();
    imu_scl_release_and_wait();
    imu_pin_sda_write(1U);
    imu_delay_half();
}

/*
 * 写一个字节, 返回从机的 ACK: 1 = 应答, 0 = 无应答。
 * MSB first, 每个 bit 在 SCL 低电平期间改变 SDA, 高电平期间被采样。
 */
static uint8_t imu_i2c_write_byte(uint8_t byte)
{
    uint8_t i;
    uint8_t ack;

    for (i = 0U; i < 8U; i++) {
        if (byte & 0x80U) {
            imu_pin_sda_write(1U);
        } else {
            imu_pin_sda_write(0U);
        }
        byte = (uint8_t)(byte << 1);

        imu_delay_half();
        imu_scl_release_and_wait();
        imu_pin_scl_write(0U);
        imu_delay_half();
    }

    /* 第 9 个时钟: 主机释放 SDA, 从机拉低表示 ACK */
    imu_pin_sda_write(1U);
    imu_delay_half();
    imu_scl_release_and_wait();
    ack = (imu_pin_sda_read() == 0U) ? 1U : 0U;   /* 低电平 = 应答 */
    imu_pin_scl_write(0U);
    imu_delay_half();

    return ack;
}

/*
 * 读一个字节, sendAck=1 表示读完要回 ACK(还要继续读), 0 表示回 NACK(最后一个字节)。
 */
static uint8_t imu_i2c_read_byte(uint8_t sendAck)
{
    uint8_t i;
    uint8_t byte = 0U;

    imu_pin_sda_write(1U);      /* 主机释放 SDA, 交给从机驱动 */

    for (i = 0U; i < 8U; i++) {
        byte = (uint8_t)(byte << 1);
        imu_delay_half();
        imu_scl_release_and_wait();
        /* 在 SCL 高电平期间采样 —— 这正是 I2C 规定的稳定窗口 */
        if (imu_pin_sda_read() != 0U) {
            byte = (uint8_t)(byte | 0x01U);
        }
        imu_pin_scl_write(0U);
        imu_delay_half();
    }

    /* 第 9 个时钟: 主机回 ACK/NACK */
    if (sendAck) {
        imu_pin_sda_write(0U);      /* ACK: 拉低 */
    } else {
        imu_pin_sda_write(1U);      /* NACK: 释放 */
    }
    imu_delay_half();
    imu_scl_release_and_wait();
    imu_pin_scl_write(0U);
    imu_pin_sda_write(1U);          /* 交还总线 */
    imu_delay_half();

    return byte;
}

/*
 * 总线死锁恢复: 若 SDA 被从机一直拉低(例如 MCU 复位时从机正读到半个字节),
 * 正常时序永远发不出起始条件。标准做法是手动发最多 9 个 SCL 脉冲, 让
 * 从机把剩下的位收完并释放 SDA, 然后再补一个停止条件。
 *
 * 为什么必须实现: 没有这个, 一次上电时序不巧就会让 IMU 永久失联,
 * 只能拔电重插 —— 车上跑着的时候出现就是"惯性功能突然没了"。
 */
static void imu_i2c_bus_recover(void)
{
    uint8_t i;

    imu_pin_sda_write(1U);
    for (i = 0U; i < IMU_BUS_RECOVER_CLKS; i++) {
        if (imu_pin_sda_read() != 0U) {
            break;      /* 从机已经释放总线, 不用再打脉冲 */
        }
        imu_pin_scl_write(0U);
        imu_delay_half();
        imu_scl_release_and_wait();
    }
    imu_i2c_stop();
}

#endif /* !IMU_HOST_TEST —— 引脚层与时序层到此结束 */

/* ==================== 3. 协议层 ==================== */

/*
 * 主机端单元测试的替换点。
 *
 * 分层之后, "协议层"(读写寄存器) 是器件层与总线时序之间的分界。
 * 测试替换这一层, 就能在不接真硬件的前提下验证**器件层全部逻辑**:
 * 地址探测顺序 / WHO_AM_I 判定 / 配置寄存器取值 / 角度积分数学 /
 * 离线降级 / 掉线恢复 —— 这些正是最容易写错、也最影响实车行为的部分。
 *
 * 为什么不替换更底下的位级时序: 那个能测, 但需要一个完整的 I2C 从机
 * 状态机; 而位级时序的正确性最终只有上真芯片才能确认(时钟延展、
 * 上拉强弱、走线电容都影响波形)。把测试放在协议层, 是"用有限精力
 * 覆盖尽可能多的真实逻辑"的选择。
 *
 * 位级时序在固件里仍由 imu_i2c_* 那一层实现, 靠接线表里的实测步骤验证。
 */
#ifdef IMU_HOST_TEST

/* 测试提供这三个函数(见 Tests/host/test_imu.c) */
uint8_t imu_hw_read_reg(uint8_t devAddr, uint8_t reg, uint8_t *value);
uint8_t imu_hw_read_regs(uint8_t devAddr, uint8_t reg, uint8_t *buf, uint8_t len);
uint8_t imu_hw_write_reg(uint8_t devAddr, uint8_t reg, uint8_t value);

#else  /* 固件版: 真实的软 I2C 事务 */

/*
 * 连读多个寄存器 (利用芯片的地址自增)。
 * 为什么需要: 陀螺 3 轴共 6 字节, 逐个读要发 6 次完整事务(每次含设置
 * 地址), 连读只要 1 次。总线事务减少 6 倍, 出错概率与耗时都显著下降。
 */
uint8_t imu_hw_read_regs(uint8_t devAddr, uint8_t reg, uint8_t *buf, uint8_t len)
{
    uint8_t ok = 1U;
    uint8_t i;

    imu_i2c_start();
    if (imu_i2c_write_byte((uint8_t)(devAddr << 1)) == 0U) {
        ok = 0U;
    } else if (imu_i2c_write_byte(reg) == 0U) {
        ok = 0U;
    } else {
        imu_i2c_start();
        if (imu_i2c_write_byte((uint8_t)((devAddr << 1) | 0x01U)) == 0U) {
            ok = 0U;
        } else {
            for (i = 0U; i < len; i++) {
                /* 最后一个字节回 NACK, 告诉从机"到此为止" */
                buf[i] = imu_i2c_read_byte((i < (uint8_t)(len - 1U)) ? 1U : 0U);
            }
        }
    }
    imu_i2c_stop();

    if (!ok) {
        imu_i2c_bus_recover();
    }
    return ok;
}

/* 读一个寄存器 */
uint8_t imu_hw_read_reg(uint8_t devAddr, uint8_t reg, uint8_t *value)
{
    return imu_hw_read_regs(devAddr, reg, value, 1U);
}

/*
 * 写一个寄存器。
 * 返回 1 = 成功(地址应答 + 寄存器应答), 0 = 失败。
 *
 * 注意每次失败都调用 bus_recover: 失败往往意味着总线状态已经乱了,
 * 不恢复的话后面所有事务都会连锁失败。
 */
uint8_t imu_hw_write_reg(uint8_t devAddr, uint8_t reg, uint8_t value)
{
    uint8_t ok = 1U;

    imu_i2c_start();
    if (imu_i2c_write_byte((uint8_t)(devAddr << 1)) == 0U) {   /* 写地址 */
        ok = 0U;
    } else if (imu_i2c_write_byte(reg) == 0U) {                /* 寄存器号 */
        ok = 0U;
    } else if (imu_i2c_write_byte(value) == 0U) {              /* 数据 */
        ok = 0U;
    }
    imu_i2c_stop();

    if (!ok) {
        imu_i2c_bus_recover();
    }
    return ok;
}

#endif /* IMU_HOST_TEST */

/* ==================== 4. 器件层 ==================== */

static uint8_t  s_status      = IMU_STATUS_OFFLINE;
static uint8_t  s_address     = IMU_ADDR_NONE;
static uint8_t  s_whoAmI      = 0U;
static int32_t  s_yawX10      = 0;
static int16_t  s_gyroZRaw    = 0;      /* 已减零漂的角速度 */
static int16_t  s_gyroZBias   = 0;
static uint16_t s_errCount    = 0U;     /* 累计失败次数 */
static uint8_t  s_failStreak  = 0U;     /* 连续失败次数 */
static uint16_t s_successCnt  = 0U;     /* 成功读取次数 */
static uint32_t s_lastMs      = 0U;     /* 上一次积分的时刻 */
/*
 * 积分余数(单位与 acc 相同, 即 1e8 分之一度 * 1000)。
 * 见 Imu_Update() 里"余数必须累积"那一段: 不保留余数的话,
 * 每周期小于 1 个单位的转动会被整数除法直接截断成 0, 慢速转动
 * 永远积不出来。
 */
static int32_t  s_yawRemainder = 0;
/*
 * 掉线自愈用: 上一次"重探"的时刻 (ms)。
 * 只在 OFFLINE 分支里用, 所以正常在线跑车时它一次都不会被读 ——
 * 这也是为什么它的存在不影响任何既有行为。
 */
static uint32_t s_reprobeMs = 0U;

/*
 * 探测候选地址。
 *
 * 判定标准(契约 §13.3): WHO_AM_I 读到 0x00 或 0xFF 视为失败, 其它值都算通。
 * 为什么不用"必须等于 0x68": MPU6050 是 0x68, 但兼容芯片(MPU6500/9250/
 * 国产替代)可能是 0x70/0x98/0x71 等。强行要求 0x68 会把能用的模块判死。
 * 反过来, 0x00(全 0, 常见于总线无上拉/器件不存在) 与 0xFF(全 1, 常见于
 * SDA 一直被拉高/器件无应答时读回) 几乎不可能是真的 ID, 用来判失败。
 *
 * 为什么地址要自动探测而不是写死 0x70: 用户手上的国产件标称 0x70, 但
 * "0x70" 可能是 7 位地址, 也可能被写成 8 位写地址(真实 7 位是 0x38)。
 * 两种情况都可能遇到, 写死一个必然有一半概率失败。
 */
static uint8_t imu_probe_address(void)
{
    static const uint8_t candidates[IMU_ADDR_CANDIDATE_NUM] = {
        IMU_ADDR_CANDIDATE_1,   /* 0x70 用户这块国产件, 优先 */
        IMU_ADDR_CANDIDATE_2,   /* 0x68 标准 MPU6050 */
        IMU_ADDR_CANDIDATE_3,   /* 0x69 AD0 拉高 */
        IMU_ADDR_CANDIDATE_4,   /* 0x38 若"0x70"是 8 位写地址 */
        IMU_ADDR_CANDIDATE_5,   /* 0x71 兼容芯片变体 */
        IMU_ADDR_CANDIDATE_6    /* 0x72 */
    };
    uint8_t i;
    uint8_t id;

    for (i = 0U; i < IMU_ADDR_CANDIDATE_NUM; i++) {
        if (imu_hw_read_reg(candidates[i], IMU_REG_WHO_AM_I, &id) != 0U) {
            if ((id != 0x00U) && (id != 0xFFU)) {
                s_whoAmI = id;
                return candidates[i];
            }
        }
    }
    return IMU_ADDR_NONE;
}

/* 写寄存器并统计失败 (初始化阶段用) */
static uint8_t imu_write_reg_checked(uint8_t reg, uint8_t value)
{
    return imu_hw_write_reg(s_address, reg, value);
}

void Imu_Init(void)
{
    uint8_t ok = 1U;

    s_status     = IMU_STATUS_OFFLINE;
    s_address    = IMU_ADDR_NONE;
    s_whoAmI     = 0U;
    s_yawX10     = 0;
    s_gyroZRaw   = 0;
    s_gyroZBias  = 0;
    s_yawRemainder = 0;
    s_errCount   = 0U;
    s_failStreak = 0U;
    s_successCnt = 0U;
    s_lastMs     = Tick_GetMs();
    /*
     * 令 s_reprobeMs = 0 而不是 s_lastMs:
     *   OFFLINE 时第一次 Update 立刻就会重探(now-0 >= 500), 不用白等 500ms。
     *   上电探测刚失败时, 那颗 LDO 可能正好在这几十毫秒内稳定下来,
     *   早一点重试能明显提高"这一局能不能用上陀螺仪"的概率。
     */
    s_reprobeMs  = 0U;

#ifndef IMU_HOST_TEST
    /*
     * 引脚初始化与总线解锁只存在于固件版:
     * 主机测试替换的是协议层, 没有真实引脚可配, 也没有总线需要解锁。
     */
    imu_pin_init();
    imu_i2c_bus_recover();      /* 上电先解锁总线, 防上次复位残留半字节 */
#endif

    s_address = imu_probe_address();
    if (s_address == IMU_ADDR_NONE) {
        /* 没找到: 保持 OFFLINE。上层会自动关闭虚线与环岛功能, 循迹照常。 */
        s_status = IMU_STATUS_OFFLINE;
        return;
    }

    /*
     * 配置顺序是有讲究的 (契约 §13.4):
     *   1. 先 PWR_MGMT_1 复位 -> 等待 -> 再唤醒并选 PLL 时钟。
     *      不复位直接配置, 寄存器可能还停在睡眠态的默认值, 配了不生效;
     *      而"不生效"在读取时会表现成"角速度恒为 0", 极难查。
     *   2. 选 PLL(X 轴陀螺) 作为时钟源, 而不是内部 8MHz RC:
     *      RC 振荡器温漂大, 会让积分出来的角度缓慢漂移。
     *   3. 再配分频/DLPF/量程。
     */
    ok &= imu_write_reg_checked(IMU_REG_PWR_MGMT_1, 0x80U);   /* 器件复位 */
    Tick_DelayMs(500U);   /* 2026-11-09: 100 -> 500ms. 模块板 LDO 比 MCU 3.3V 轨
                           * 稳定得晚, 100ms 不够 -> 上电探测失败 -> 走自愈
                           * 路径 -> bias=0 -> yaw 以 52 度/秒疯涨。见
                           * Docs/MPU6050零漂故障诊断与修复_2026-11-09.md 修改1 */
    ok &= imu_write_reg_checked(IMU_REG_PWR_MGMT_1, 0x01U);   /* 唤醒 + PLL 时钟 */
    Tick_DelayMs(10U);

    ok &= imu_write_reg_checked(IMU_REG_SMPLRT_DIV,  IMU_SMPLRT_DIV_VALUE);
    ok &= imu_write_reg_checked(IMU_REG_CONFIG,      IMU_CONFIG_DLPF_VALUE);
    ok &= imu_write_reg_checked(IMU_REG_GYRO_CONFIG, IMU_GYRO_CONFIG_VALUE);
    ok &= imu_write_reg_checked(IMU_REG_ACCEL_CONFIG, 0x00U);  /* ±2g, 本工程不用 */
    ok &= imu_write_reg_checked(IMU_REG_INT_ENABLE,  0x00U);   /* 用轮询, 不开中断 */
    ok &= imu_write_reg_checked(IMU_REG_INT_PIN_CFG, 0x00U);   /* 中断脚默认 */

    if (ok == 0U) {
        /* 配置写失败: 认为模块不可用, 但地址保留供串口显示(便于区分"地址对但写不进") */
        s_status = IMU_STATUS_OFFLINE;
        return;
    }

    s_status = IMU_STATUS_ONLINE;

    /* 上电自动做一次零漂校准。此时车必须静止(调用方负责, 见 main.c 注释) */
    (void)Imu_CalibrateGyro();

    s_lastMs = Tick_GetMs();
}

/*
 * 读一次角速度 (Z 轴)。
 * 返回 1 = 成功, 0 = 失败。
 *
 * 为什么连读 6 字节而不是只读 Z 的 2 字节:
 *   - 少一次"设置寄存器地址"的事务, 出错机会减半;
 *   - 时序上 GX/GY/GZ 是同一采样时刻的快照, 连读保证一致性
 *     (虽然本工程只关心 GZ, 但保持这个习惯, 将来要加倾角/俯仰时不用改)。
 */
static uint8_t imu_read_gyro_z(int16_t *raw)
{
    uint8_t buf[6];
    int16_t gz;

    if (imu_hw_read_regs(s_address, IMU_REG_GYRO_XOUT_H, buf, 6U) == 0U) {
        return 0U;
    }

    /* 高字节在前 (大端), 拼成有符号 16 位 */
    gz = (int16_t)(((uint16_t)buf[4] << 8) | (uint16_t)buf[5]);

    *raw = gz;
    return 1U;
}

/*
 * 零漂校准: 连续采 IMU_CALIB_SAMPLES 次, 取平均作为偏置。
 *
 * 为什么必须校准: 便宜的 MEMS 陀螺有固有零偏(静止时读数不是 0, 可能是
 * 几十个 LSB)。不扣掉的话, 积分会随时间线性增长 —— 静止放 10 秒角度
 * 就漂几十度, 环岛判断直接失效。
 *
 * 为什么不取更多样本: 32 次 × 约 0.5ms(6 字节 I2C) ≈ 16ms, 对启动
 * 时间无感; 再多也压不掉温漂, 只会延长"车必须静止"的时间。
 *
 * ⚠️ 采样期间车必须静止。若在转动, 平均出来的是"转动角速度", 之后
 * 一直往反方向漂, 症状是"车明明没转, 串口 yaw 却一直变"。
 */
uint8_t Imu_CalibrateGyro(void)
{
    int32_t sum = 0;
    int16_t raw = 0;
    uint16_t i;
    uint16_t good = 0U;

    if (s_status == IMU_STATUS_OFFLINE) {
        return 0U;
    }

    for (i = 0U; i < IMU_CALIB_SAMPLES; i++) {
        if (imu_read_gyro_z(&raw) != 0U) {
            sum += (int32_t)raw;
            good++;
        }
        Tick_DelayMs(2U);   /* 2026-11-09: 1 -> 2ms. 采样率配平到 200Hz
                             * (IMU_SMPLRT_DIV_VALUE=4), 避免读到重复样本 */
    }

    if (good == 0U) {
        return 0U;
    }

    s_gyroZBias = (int16_t)(sum / (int32_t)good);
    s_yawX10    = 0;            /* 校准后从 0 开始算 */
    s_yawRemainder = 0;         /* 余数一并清, 避免把校准前的零头带进来 */
    s_lastMs    = Tick_GetMs();
    return 1U;
}

void Imu_Update(void)
{
    uint32_t now;
    uint32_t dtMs;
    int16_t  raw = 0;
    int32_t  gyro;      /* 已减零漂的角速度, LSB */
    int64_t  acc;       /* 角度增量的中间量, 用 64 位避免溢出 */

    now = Tick_GetMs();

    if (s_status == IMU_STATUS_OFFLINE) {
        /*
         * ---- 掉线自愈 (2026-10-30 新增) ----
         *
         * 原先这里直接 return, 于是"上电探测失败一次 = 整个运行期都没有
         * 陀螺仪"。而失败最常见的原因是 MPU 板上那颗 LDO 的输出比 MCU
         * 的 3.3V 轨晚几十毫秒稳定 —— 纯时序问题, 硬件是好的。
         * 现在的做法: 每 IMU_REPROBE_INTERVAL_MS 重探一次, 通了就自动
         * 上线, 不需要人按复位。
         *
         * 三条硬约束 (任何一个写错都会出更难查的 bug):
         *   1) **绝不阻塞控制环**: 重探只在到点时做一次, 且失败立刻返回,
         *      不在这里做 delay 循环。整个重探最坏几百微秒, 摊到 500ms
         *      里对 5ms 控制周期没有可感知影响。
         *   2) **重探成功后必须走"恢复首拍不积分"路径**: 靠下面
         *      `s_status == IMU_STATUS_LOST` 的分支完成。所以这里探测成功
         *      **不能**直接把状态置成 ONLINE, 而要置成 LOST, 由那一分支
         *      负责对齐 s_lastMs 并跳过本次积分。否则会把"离线这段时长"
         *      当成一次巨大的 dt 灌进 yaw。
         *   3) **保留原零漂**: 重探时刻车可能在跑, 不适合重新校准。原
         *      s_gyroZBias 继续用; 若不可信由上层 Imu_ResetYaw() 处理。
         */
        if ((uint32_t)(now - s_reprobeMs) < (uint32_t)IMU_REPROBE_INTERVAL_MS) {
            return;
        }
        s_reprobeMs = now;

        s_address = imu_probe_address();
        if (s_address == IMU_ADDR_NONE) {
            return;     /* 还是没找到: 继续等下一个间隔, 不打扰控制环 */
        }

        /*
         * 找到了: 重新配置一遍。
         *
         * ⚠️ 这里**故意不做** "PWR_MGMT_1=0x80 器件复位 + 100ms 等待":
         *    那个 100ms 是 Tick_DelayMs 忙等, 会把 5ms 控制环卡住 20 拍,
         *    车会带着旧 PWM 继续直冲一段 —— 在弯道里重连时这足以冲出去。
         *
         *    不做复位的依据: 走到这里说明上电时从没配置成功过, 芯片仍在
         *    上电默认态(睡眠); 直接写 PWR_MGMT_1=0x01 唤醒即可。即使是
         *    "探测到了但配置写失败" 那种情况, 下面的整组写也会把每个
         *    寄存器覆盖成正确值, 不需要靠复位来兜底。
         *
         *    代价: 若芯片真处于异常态, 本次配置可能失败 —— 那就当没找到,
         *    下个 500ms 再试。自愈是个循环, 不指望一次成功。
         */
        {
            uint8_t ok2 = 1U;
            ok2 &= imu_write_reg_checked(IMU_REG_PWR_MGMT_1, 0x01U);  /* 唤醒 + PLL */
            Tick_DelayMs(10U);                                        /* 2 拍, 可接受 */
            ok2 &= imu_write_reg_checked(IMU_REG_SMPLRT_DIV,  IMU_SMPLRT_DIV_VALUE);
            ok2 &= imu_write_reg_checked(IMU_REG_CONFIG,      IMU_CONFIG_DLPF_VALUE);
            ok2 &= imu_write_reg_checked(IMU_REG_GYRO_CONFIG, IMU_GYRO_CONFIG_VALUE);
            ok2 &= imu_write_reg_checked(IMU_REG_ACCEL_CONFIG, 0x00U);
            ok2 &= imu_write_reg_checked(IMU_REG_INT_ENABLE,  0x00U);
            ok2 &= imu_write_reg_checked(IMU_REG_INT_PIN_CFG, 0x00U);
            if (ok2 == 0U) {
                s_address = IMU_ADDR_NONE;
                return;
            }
        }

        /*
         * 置为 LOST 而不是 ONLINE: 让下面 LOST 分支去对齐 s_lastMs 并
         * 跳过本次积分。见本块约束 2)。
         */
        s_failStreak = 0U;
        s_gyroZRaw   = 0;
        /*
         * 2026-11-09 修复(见 Docs/MPU6050零漂故障诊断与修复_2026-11-09.md 修改4):
         * 自愈上线后**补做一次零漂校准**。
         *
         * 原设计刻意不校准(见 Imu.h), 理由是"重探时刻车可能在跑, 静止取
         * 平均的前提不成立"。但实测后果更严重: 上电探测因 LDO 稳定时序
         * 屡屡失败, 陀螺仪全靠这条自愈路径上线, 于是【整局都在用 bias=0
         * 跑】, 静止零漂 804 LSB(49 度/秒)原样积分, yaw 每秒涨 52 度。
         *
         * 取舍: 车在动时采到的零偏确实不可信, 但 bias=0 是 100% 错。
         * 宁可采到一个"可能含运动分量"的零偏, 也不要一个必然错误的 0。
         * 且 500ms 才重探一次, 车真在弯里的概率很低。
         */
        s_status = IMU_STATUS_ONLINE;
        (void)Imu_CalibrateGyro();
        return;   /* 本拍不积分: 校准内部已重置 s_lastMs, 下一拍 dt 正常 */
    }

    if (imu_read_gyro_z(&raw) == 0U) {
        /* 读失败: 累计失败次数, 不更新角度(宁可少积一点, 不要积错) */
        s_errCount++;
        if (s_failStreak < 0xFFU) {
            s_failStreak++;
        }
        if ((s_failStreak >= IMU_ERR_LIMIT) && (s_status == IMU_STATUS_ONLINE)) {
            /*
             * 连续失败到门限: 判为掉线。控制层看到 LOST 后会关闭惯性功能,
             * 循迹继续 —— 这比"带着错误的 yaw 硬跑"安全得多。
             */
            s_status = IMU_STATUS_LOST;
        }
        return;
    }

    s_failStreak = 0U;
    s_successCnt++;

    /*
     * 曾经掉线, 现在又能读了: 自动恢复在线, 不需要重启。
     *
     * ⚠️ 但恢复的这一拍**只对齐时间基准, 不积分**(见下面 reacquired)。
     * 原因: 掉线期间 s_lastMs 一直停在上次成功读的时刻没动, 所以恢复的
     * 首拍算出的 dt 等于"整个掉线时长", 会被 IMU_MAX_DT_MS 钳到 100ms,
     * 然后**无条件**按 100ms 灌进去一大段角度 —— 而这段角度完全是无中
     * 生有的(那段时间根本没采到数据)。
     *
     * 实测(复核报告 §S1): 100°/s 转着、掉线 2000ms, 恢复首拍 yaw 会从
     * 100 直接跳到 200, 凭空多出 10.0 度, 而且这一拍之后 lastMs 已经对齐,
     * 这个假角度就永久留在累积值里了。10 度对 360 度的环岛是 2.8%,
     * 而 LF_ROUND_EXIT_DEG(15 度)与它同量级 —— 足以把出口判定推歪。
     *
     * 正确做法: 恢复的那一拍把 dt 当作"不可知", 只更新基准时间就返回。
     */
    if (s_status == IMU_STATUS_LOST) {
        s_status = IMU_STATUS_ONLINE;
        /* 与下面的积分路径保持同一个符号约定(见下方"符号在这里翻转"注释) */
        s_gyroZRaw = (int16_t)(-((int32_t)raw - (int32_t)s_gyroZBias));
        s_lastMs = now;     /* 只对齐时间基准, 不积这一段 */
        return;
    }

    /* 减去零漂 */
    gyro = (int32_t)raw - (int32_t)s_gyroZBias;

    /*
     * ===== 2026-10-29 实车标定: 符号在这里翻转一次 =====
     *
     * 目的: 让 yaw 满足头文件里的约定 —— **正 = 右转(俯视顺时针)**。
     *
     * 为什么必须翻: MPU6050 平放(芯片朝上, Z 轴指向天)时, 按右手定则
     * 绕 Z 轴的正向旋转在生产厂定义里是**逆时针**。也就是说车向右转时,
     * GYRO_ZOUT 读出来是**负数**, 与原代码假设的"右转 yaw 增大"正好相反。
     *
     * 实测证据(trace2, 一次真实直角弯):
     *   采样到的 PIVOT 段里 dir=+1(判为右转), 而 yaw 从 -360 单调
     *   变到 -762 —— 转了约 40 度, 但 yaw 是在**减小**。
     *   于是 CornerTurn 里的 turned = dir*(yaw-yawStart) = +1*(-402) = -402,
     *   被 clamp 成 0, remain 恒等于 900, 角度闭环从头到尾没生效,
     *   每次转向都只能跑满 CT_PIVOT_TIMEOUT_MS(1500ms) 超时放弃 ——
     *   这就是"转弯一下转过 120 度"的根因。
     *
     * 为什么改在这里而不是改 CornerTurn / LineFollower:
     *   1) 极性只在这一处定义, 与 LINE_ACTIVE_LEVEL 的做法一致,
     *      上层全部无感, 两份可读性都更好;
     *   2) CornerTurn 与 LineFollower(环岛) 都按
     *      "dir * (yaw - yawEnter)" 的约定算累计角, 改这一处两边同时正确;
     *   3) 测试桩 test_linefollower.c 只桩掉了 Imu_GetYawX10, 不受影响。
     *
     * ⚠️ 不要改成"只翻 CornerTurn 里的 dir": 那样环岛的角度闭环会反着算,
     *    而且是静默错误(环岛能进不能出), 比这次的问题更难查。
     */
    gyro = -gyro;
    s_gyroZRaw = (int16_t)gyro;

    /*
     * 时间差用真实值, 不假设恒为 5ms。
     * 为什么: 主循环可能因为串口打印、长耗时分支而抖动; 若按固定 5ms
     * 积分, 抖动会直接变成角度误差(漏掉的时间永远补不回来)。
     */
    dtMs = (uint32_t)(now - s_lastMs);
    s_lastMs = now;

    if (dtMs == 0U) {
        return;             /* 同一毫秒内重复调用: 不积, 避免无意义的开销 */
    }
    if (dtMs > IMU_MAX_DT_MS) {
        /*
         * 时间差过大(被长阻塞): 钳位。这段区间中间没有采样, 真实转过的
         * 角度无从得知, 直接乘上去会把一个巨大的假角度灌进来。
         * 宁可少积这一小段(承认数据丢失), 也不要积错。
         */
        dtMs = IMU_MAX_DT_MS;
    }

    /*
     * 角度换算 (整数运算, 全工程不用浮点做积分):
     *
     *   1 LSB = 1/16.4 °/s
     *   角度(0.1°) = gyro(LSB) × dt(ms) × (1000/16.4)/1000 × 10
     *              = gyro × dt × 609.76 / 1000
     *
     * 为避免 609.76 的小数, 分子分母同乘 100000:
     *   Δ(0.1°) = gyro × dt × 60976 / 1e8
     *
     * 中间量 gyro(最大约 32768) × dt(最大 100) × 60976 ≈ 2.0e11,
     * 超出 int32(2.1e9), 所以必须用 int64 中转。
     *
     * =================================================================
     * ⚠️ 余数必须累积, 否则低速时会"永远积不出来"
     * -----------------------------------------------------------------
     * 直接用整数除法有个致命问题: 每次 Update 的结果都会被**截断**。
     * 算一下实际量级: 控制周期 5ms, 车以 10°/s 转 -> 每周期只转过
     * 0.05°, 即 0.5 个"0.1度"单位。整数除法 0.5 -> 0, 于是**每一步都
     * 被截断成 0, 角度永远不增长**。实车上表现为"车明明在转, 串口
     * yaw 一直是 0" —— 环岛闭环就彻底失效了。
     *
     * 更隐蔽的是: 只要角速度低于约 20°/s(即每周期 < 1 个 0.1度单位),
     * 就会被完全吃掉。而慢速微调恰恰是环岛中最常见的状态。
     *
     * 解法: 把除法的**余数**留到下一次继续累加(定点小数的标准做法)。
     * 这样虽然单步不足 1 个单位, 累积几拍之后就会补上, 长期精度与
     * 浮点积分等价, 但仍是纯整数运算。
     */
    acc = (int64_t)gyro * (int64_t)dtMs * (int64_t)60976;

    /* 把上一拍攒下的余数加进来 */
    acc += (int64_t)s_yawRemainder;

    s_yawX10 += (int32_t)(acc / (int64_t)100000000);

    /* 保存本次的余数(可能是负数, C99 的 / 与 % 都是向零截断, 一致) */
    s_yawRemainder = (int32_t)(acc % (int64_t)100000000);

    /*
     * 关于"为什么不在这里做角度归一化到 ±180°":
     * 环岛闭环要判断"是否已转过 360°", 所以角度必须是**连续累加**的,
     * 不能 wrap。int32 承载 0.1 度可以连续积到 2.1e8 度, 足够跑几百小时,
     * 不存在溢出风险。需要"当前朝向"时由调用方自己做取模。
     */
}

uint8_t Imu_GetStatus(void)
{
    return s_status;
}

uint8_t Imu_GetAddress(void)
{
    return s_address;
}

uint8_t Imu_GetWhoAmI(void)
{
    return s_whoAmI;
}

int32_t Imu_GetYawX10(void)
{
    /* 离线时返回 0: 控制层用 0 也不会误判(见契约 §15.4 离线降级) */
    if (s_status == IMU_STATUS_OFFLINE) {
        return 0;
    }
    return s_yawX10;
}

int16_t Imu_GetGyroZRaw(void)
{
    return s_gyroZRaw;
}

int16_t Imu_GetGyroZBias(void)
{
    return s_gyroZBias;
}

void Imu_ResetYaw(void)
{
    s_yawX10       = 0;
    s_yawRemainder = 0;     /* 归零时余数也要清, 否则会把上一段的零头带进来 */
    s_lastMs       = Tick_GetMs();
}

uint16_t Imu_GetErrorCount(void)
{
    return s_errCount;
}

/* ===== V8 新增: 加速度计三轴原始读数 (±2g, 16384 LSB/g) ===== */
uint8_t Imu_ReadAccel(int16_t *ax, int16_t *ay, int16_t *az)
{
    uint8_t buf[6];
    int16_t x, y, z;

    if ((ax == 0) || (ay == 0) || (az == 0)) {
        return 0U;
    }
    /* 离线直接返回 0, 不做无谓的总线事务 */
    if ((s_status != IMU_STATUS_ONLINE) && (s_status != IMU_STATUS_LOST)) {
        *ax = *ay = *az = 0;
        return 0U;
    }

    if (imu_hw_read_regs(s_address, IMU_REG_ACCEL_XOUT_H, buf, 6U) == 0U) {
        *ax = *ay = *az = 0;
        return 0U;
    }

    x = (int16_t)(((uint16_t)buf[0] << 8) | (uint16_t)buf[1]);
    y = (int16_t)(((uint16_t)buf[2] << 8) | (uint16_t)buf[3]);
    z = (int16_t)(((uint16_t)buf[4] << 8) | (uint16_t)buf[5]);

    *ax = x;
    *ay = y;
    *az = z;
    return 1U;
}
