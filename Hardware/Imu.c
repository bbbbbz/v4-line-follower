#include "Imu.h"
#include "Tick.h"

/*
 * 软件 I2C(PB3=SDA, PB4=SCL, 开漏输出) + MPU6050 寄存器读写 + Z 轴角速度积分。
 * IMU_HOST_TEST 打开时用外部桩函数替换硬件读写, 便于在 PC 上跑单元测试。
 */

#define IMU_SDA_PORT        GPIOB
#define IMU_SCL_PORT        GPIOB
#define IMU_SDA_PIN         GPIO_Pin_3
#define IMU_SCL_PIN         GPIO_Pin_4

#define IMU_HALF_PERIOD_US  2U     /* SCL 半周期, 约 250kHz */
#define IMU_SCL_STRETCH_MAX 50U    /* 等待从机释放 SCL 的最大半周期数 */
#define IMU_BUS_RECOVER_CLKS 9U    /* 总线恢复时补发的时钟数 */

#ifndef IMU_HOST_TEST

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

    /* PB3/PB4 复位后是 JTAG 引脚, 关掉 JTAG(保留 SWD) 才能当普通 GPIO */
    GPIO_PinRemapConfig(GPIO_Remap_SWJ_JTAGDisable, ENABLE);

    GPIO_InitStructure.GPIO_Pin   = IMU_SDA_PIN | IMU_SCL_PIN;
    GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_Out_OD;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(IMU_SDA_PORT, &GPIO_InitStructure);

    imu_pin_sda_write(1U);
    imu_pin_scl_write(1U);
}

static void imu_delay_half(void)
{
    Tick_DelayUs(IMU_HALF_PERIOD_US);
}

/* 释放 SCL 并等待从机(时钟延展时 SCL 会被从机拉低, 有上限防死等) */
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
    imu_pin_sda_write(1U);
    imu_scl_release_and_wait();
    imu_pin_sda_write(0U);
    imu_delay_half();
    imu_pin_scl_write(0U);
    imu_delay_half();
}

static void imu_i2c_stop(void)
{
    imu_pin_sda_write(0U);
    imu_delay_half();
    imu_scl_release_and_wait();
    imu_pin_sda_write(1U);
    imu_delay_half();
}

/* 发送一字节, 返回 1 = 收到 ACK, 0 = NACK/超时 */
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

    imu_pin_sda_write(1U);
    imu_delay_half();
    imu_scl_release_and_wait();
    ack = (imu_pin_sda_read() == 0U) ? 1U : 0U;
    imu_pin_scl_write(0U);
    imu_delay_half();

    return ack;
}

/* 读一字节; sendAck=1 回 ACK(还要继续读), 0 回 NACK(最后一字节) */
static uint8_t imu_i2c_read_byte(uint8_t sendAck)
{
    uint8_t i;
    uint8_t byte = 0U;

    imu_pin_sda_write(1U);

    for (i = 0U; i < 8U; i++) {
        byte = (uint8_t)(byte << 1);
        imu_delay_half();
        imu_scl_release_and_wait();

        if (imu_pin_sda_read() != 0U) {
            byte = (uint8_t)(byte | 0x01U);
        }
        imu_pin_scl_write(0U);
        imu_delay_half();
    }

    if (sendAck) {
        imu_pin_sda_write(0U);
    } else {
        imu_pin_sda_write(1U);
    }
    imu_delay_half();
    imu_scl_release_and_wait();
    imu_pin_scl_write(0U);
    imu_pin_sda_write(1U);
    imu_delay_half();

    return byte;
}

/* 总线恢复: 主机补发最多 9 个时钟让从机吐完未完的字节, 再发 STOP */
static void imu_i2c_bus_recover(void)
{
    uint8_t i;

    imu_pin_sda_write(1U);
    for (i = 0U; i < IMU_BUS_RECOVER_CLKS; i++) {
        if (imu_pin_sda_read() != 0U) {
            break;
        }
        imu_pin_scl_write(0U);
        imu_delay_half();
        imu_scl_release_and_wait();
    }
    imu_i2c_stop();
}

#endif

/* ============================== 寄存器读写 ============================== */
#ifdef IMU_HOST_TEST

uint8_t imu_hw_read_reg(uint8_t devAddr, uint8_t reg, uint8_t *value);
uint8_t imu_hw_read_regs(uint8_t devAddr, uint8_t reg, uint8_t *buf, uint8_t len);
uint8_t imu_hw_write_reg(uint8_t devAddr, uint8_t reg, uint8_t value);

#else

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

uint8_t imu_hw_read_reg(uint8_t devAddr, uint8_t reg, uint8_t *value)
{
    return imu_hw_read_regs(devAddr, reg, value, 1U);
}

uint8_t imu_hw_write_reg(uint8_t devAddr, uint8_t reg, uint8_t value)
{
    uint8_t ok = 1U;

    imu_i2c_start();
    if (imu_i2c_write_byte((uint8_t)(devAddr << 1)) == 0U) {
        ok = 0U;
    } else if (imu_i2c_write_byte(reg) == 0U) {
        ok = 0U;
    } else if (imu_i2c_write_byte(value) == 0U) {
        ok = 0U;
    }
    imu_i2c_stop();

    if (!ok) {
        imu_i2c_bus_recover();
    }
    return ok;
}

#endif

/* ============================== 内部状态 ============================== */
static uint8_t  s_status      = IMU_STATUS_OFFLINE;
static uint8_t  s_address     = IMU_ADDR_NONE;
static uint8_t  s_whoAmI      = 0U;
static int32_t  s_yawX10      = 0;      /* 航向角 x10 */
static int16_t  s_gyroZRaw    = 0;      /* 去零偏后的角速度(LSB) */
static int16_t  s_gyroZBias   = 0;      /* 零偏(LSB) */
static uint16_t s_errCount    = 0U;
static uint8_t  s_failStreak  = 0U;
static uint16_t s_successCnt  = 0U;
static uint32_t s_lastMs      = 0U;     /* 上次积分时间戳 */
static int32_t  s_yawRemainder = 0;     /* 积分余量(64 位累加的余数部分) */
static uint32_t s_reprobeMs   = 0U;     /* 上次离线重探测时间戳 */

/* 依次探测候选地址, 读到 WHO_AM_I 不是 0x00/0xFF 即认定在线 */
static uint8_t imu_probe_address(void)
{
    static const uint8_t candidates[IMU_ADDR_CANDIDATE_NUM] = {
        IMU_ADDR_CANDIDATE_1,
        IMU_ADDR_CANDIDATE_2,
        IMU_ADDR_CANDIDATE_3,
        IMU_ADDR_CANDIDATE_4,
        IMU_ADDR_CANDIDATE_5,
        IMU_ADDR_CANDIDATE_6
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

static uint8_t imu_write_reg_checked(uint8_t reg, uint8_t value)
{
    return imu_hw_write_reg(s_address, reg, value);
}

/* ============================== 对外接口 ============================== */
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
    s_reprobeMs  = 0U;

#ifndef IMU_HOST_TEST
    imu_pin_init();
    imu_i2c_bus_recover();
#endif

    s_address = imu_probe_address();
    if (s_address == IMU_ADDR_NONE) {
        s_status = IMU_STATUS_OFFLINE;
        return;
    }

    /* 复位器件, 等 500ms 稳定后时钟切到 X 轴陀螺 PLL */
    ok &= imu_write_reg_checked(IMU_REG_PWR_MGMT_1, 0x80U);
    Tick_DelayMs(500U);

    ok &= imu_write_reg_checked(IMU_REG_PWR_MGMT_1, 0x01U);
    Tick_DelayMs(10U);

    ok &= imu_write_reg_checked(IMU_REG_SMPLRT_DIV,  IMU_SMPLRT_DIV_VALUE);
    ok &= imu_write_reg_checked(IMU_REG_CONFIG,      IMU_CONFIG_DLPF_VALUE);
    ok &= imu_write_reg_checked(IMU_REG_GYRO_CONFIG, IMU_GYRO_CONFIG_VALUE);
    ok &= imu_write_reg_checked(IMU_REG_ACCEL_CONFIG, 0x00U);
    ok &= imu_write_reg_checked(IMU_REG_INT_ENABLE,  0x00U);
    ok &= imu_write_reg_checked(IMU_REG_INT_PIN_CFG, 0x00U);

    if (ok == 0U) {
        s_status = IMU_STATUS_OFFLINE;
        return;
    }

    s_status = IMU_STATUS_ONLINE;

    (void)Imu_CalibrateGyro();

    s_lastMs = Tick_GetMs();
}

/* 读 6 字节(GYRO_X/Y/Z), 取 Z 轴 */
static uint8_t imu_read_gyro_z(int16_t *raw)
{
    uint8_t buf[6];
    int16_t gz;

    if (imu_hw_read_regs(s_address, IMU_REG_GYRO_XOUT_H, buf, 6U) == 0U) {
        return 0U;
    }

    gz = (int16_t)(((uint16_t)buf[4] << 8) | (uint16_t)buf[5]);

    *raw = gz;
    return 1U;
}

uint8_t Imu_CalibrateGyro(void)
{
    int32_t sum = 0;
    int16_t raw = 0;
    uint16_t i;
    uint16_t good = 0U;

    if (s_status == IMU_STATUS_OFFLINE) {
        return 0U;
    }

    /* 静止采样 256 次(间隔 2ms)求平均零偏, 读失败的样本丢弃 */
    for (i = 0U; i < IMU_CALIB_SAMPLES; i++) {
        if (imu_read_gyro_z(&raw) != 0U) {
            sum += (int32_t)raw;
            good++;
        }
        Tick_DelayMs(2U);
    }

    if (good == 0U) {
        return 0U;
    }

    s_gyroZBias = (int16_t)(sum / (int32_t)good);
    s_yawX10    = 0;
    s_yawRemainder = 0;
    s_lastMs    = Tick_GetMs();
    return 1U;
}

void Imu_Update(void)
{
    uint32_t now;
    uint32_t dtMs;
    int16_t  raw = 0;
    int32_t  gyro;
    int64_t  acc;

    now = Tick_GetMs();

    /* 离线: 按间隔重探测并重新配置(不走 500ms 复位, 避免主循环卡顿) */
    if (s_status == IMU_STATUS_OFFLINE) {
        if ((uint32_t)(now - s_reprobeMs) < (uint32_t)IMU_REPROBE_INTERVAL_MS) {
            return;
        }
        s_reprobeMs = now;

        s_address = imu_probe_address();
        if (s_address == IMU_ADDR_NONE) {
            return;
        }

        {
            uint8_t ok2 = 1U;
            ok2 &= imu_write_reg_checked(IMU_REG_PWR_MGMT_1, 0x01U);
            Tick_DelayMs(10U);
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

        s_failStreak = 0U;
        s_gyroZRaw   = 0;

        s_status = IMU_STATUS_ONLINE;
        (void)Imu_CalibrateGyro();
        return;
    }

    if (imu_read_gyro_z(&raw) == 0U) {
        s_errCount++;
        if (s_failStreak < 0xFFU) {
            s_failStreak++;
        }
        if ((s_failStreak >= IMU_ERR_LIMIT) && (s_status == IMU_STATUS_ONLINE)) {
            s_status = IMU_STATUS_LOST;
        }
        return;
    }

    s_failStreak = 0U;
    s_successCnt++;

    /* LOST 恢复: 只更新时间基准, 不做积分, 防止时间跳变带来角度突变 */
    if (s_status == IMU_STATUS_LOST) {
        s_status = IMU_STATUS_ONLINE;

        s_gyroZRaw = (int16_t)(-((int32_t)raw - (int32_t)s_gyroZBias));
        s_lastMs = now;
        return;
    }

    /* 去零偏, 取反使正值为右转(与整车角度约定一致) */
    gyro = (int32_t)raw - (int32_t)s_gyroZBias;

    gyro = -gyro;
    s_gyroZRaw = (int16_t)gyro;

    dtMs = (uint32_t)(now - s_lastMs);
    s_lastMs = now;

    if (dtMs == 0U) {
        return;
    }
    if (dtMs > IMU_MAX_DT_MS) {
        dtMs = IMU_MAX_DT_MS;
    }

    /* yawX10 += gyro / 16.4 * dt(ms) / 1000 * 10
     *        = gyro * dt * 60976 / 1e8
     * acc 为 64 位整数, 余数存 s_yawRemainder 留给下一拍, 不丢精度 */
    acc = (int64_t)gyro * (int64_t)dtMs * (int64_t)60976;

    acc += (int64_t)s_yawRemainder;

    s_yawX10 += (int32_t)(acc / (int64_t)100000000);

    s_yawRemainder = (int32_t)(acc % (int64_t)100000000);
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
    s_yawRemainder = 0;
    s_lastMs       = Tick_GetMs();
}

uint16_t Imu_GetErrorCount(void)
{
    return s_errCount;
}

uint8_t Imu_ReadAccel(int16_t *ax, int16_t *ay, int16_t *az)
{
    uint8_t buf[6];
    int16_t x, y, z;

    if ((ax == 0) || (ay == 0) || (az == 0)) {
        return 0U;
    }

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
