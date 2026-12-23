#ifndef __IMU_H
#define __IMU_H

/*
 * =====================================================================
 * Imu —— MPU6050 陀螺仪(软件 I2C, 只取 Z 轴角速度积分航向角)
 * ---------------------------------------------------------------------
 * 所属层次 : 感知层
 * 调用节拍 : Imu_Update() 由主循环周期调用(5ms 拍); 离线时每 500ms 重探测一次
 * 输入     : PB3=SDA, PB4=SCL(软件 I2C, 开漏, 释放 JTAG 保留 SWD)
 * 输出     : 航向角 yaw x10(0.1°, 正 = 右转) / 原始角速度 / 在线状态
 * 关键参数 : I2C 半周期 2us · 量程 ±2000dps(16.4 LSB/dps) · 采样率 1kHz/5 · DLPF 21Hz
 * 硬件依赖 : MPU6050(I2C 地址自动探测 0x70/0x68/0x69/0x38/0x71/0x72)
 * =====================================================================
 * 约定:
 *   - 上电初始化失败时状态为 OFFLINE, Update 内部定期重探测, 不阻塞主流程。
 *   - 连续 IMU_ERR_LIMIT 次读失败由 ONLINE 转 LOST; 再读成功自动恢复 ONLINE。
 *   - 航向角用 64 位累加器保留小数余量, 长时间运行不丢精度。
 */

#include "stm32f10x.h"

#define IMU_ADDR_NONE           0x00U

/* 上电探测的候选 7 位地址, 按顺序尝试 */
#define IMU_ADDR_CANDIDATE_1    0x70U
#define IMU_ADDR_CANDIDATE_2    0x68U
#define IMU_ADDR_CANDIDATE_3    0x69U
#define IMU_ADDR_CANDIDATE_4    0x38U
#define IMU_ADDR_CANDIDATE_5    0x71U
#define IMU_ADDR_CANDIDATE_6    0x72U
#define IMU_ADDR_CANDIDATE_NUM  6U

#define IMU_STATUS_OFFLINE      0    /* 未找到器件 */
#define IMU_STATUS_ONLINE       1    /* 正常 */
#define IMU_STATUS_LOST         2    /* 连续读失败, 等待恢复 */

#define IMU_ERR_LIMIT           10U  /* 连续失败阈值 */
#define IMU_CALIB_SAMPLES       256U /* 零偏校准采样数 */
#ifndef IMU_REPROBE_INTERVAL_MS
#define IMU_REPROBE_INTERVAL_MS 500U /* 离线重探测间隔 */
#endif

/* 寄存器地址 */
#define IMU_REG_SMPLRT_DIV      0x19U
#define IMU_REG_CONFIG          0x1AU
#define IMU_REG_GYRO_CONFIG     0x1BU
#define IMU_REG_ACCEL_CONFIG    0x1CU
#define IMU_REG_INT_PIN_CFG     0x37U
#define IMU_REG_INT_ENABLE      0x38U
#define IMU_REG_ACCEL_XOUT_H    0x3BU
#define IMU_REG_GYRO_XOUT_H     0x43U
#define IMU_REG_PWR_MGMT_1      0x6BU
#define IMU_REG_PWR_MGMT_2      0x6CU
#define IMU_REG_WHO_AM_I        0x75U

/* 配置值: 分频 4(1kHz/(1+4)=200Hz) · DLPF 4(21Hz) · 陀螺 ±2000dps */
#define IMU_SMPLRT_DIV_VALUE    0x04U
#define IMU_CONFIG_DLPF_VALUE   0x04U
#define IMU_GYRO_CONFIG_VALUE   0x18U
#define IMU_GYRO_LSB_PER_DPS    16.4f

#define IMU_ANGLE_SCALE         100000L  /* 航向角积分放大倍数(保留余量用) */
#define IMU_MAX_DT_MS           100U     /* 单次积分最大时间步长, 防卡顿突跳 */

void    Imu_Init(void);
void    Imu_Update(void);

uint8_t Imu_GetStatus(void);       /* IMU_STATUS_* */
uint8_t Imu_GetAddress(void);      /* 探测到的 7 位地址, 无则 IMU_ADDR_NONE */
uint8_t Imu_GetWhoAmI(void);
int32_t Imu_GetYawX10(void);       /* 航向角 x10, 离线时返回 0 */
int16_t Imu_GetGyroZRaw(void);     /* 去零偏、已换向后 Z 轴角速度(LSB) */
int16_t Imu_GetGyroZBias(void);    /* 静止零偏(LSB) */
void    Imu_ResetYaw(void);        /* 航向角清零(不重新校准) */
uint8_t Imu_CalibrateGyro(void);   /* 静止采样 256 次求零偏并清零航向; 1=成功 */
uint16_t Imu_GetErrorCount(void);
uint8_t Imu_ReadAccel(int16_t *ax, int16_t *ay, int16_t *az); /* 1=成功 */

#endif
