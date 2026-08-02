#include "ICM45686.h"
#include "spi.h"
#include "math.h"
#include <string.h>

extern SPI_HandleTypeDef hspi1;

// ============================================================
// CS宏定义
// ============================================================
#define ICM_CS_LOW()  HAL_GPIO_WritePin(CS_GPIO_Port, CS_Pin, GPIO_PIN_RESET)
#define ICM_CS_HIGH() HAL_GPIO_WritePin(CS_GPIO_Port, CS_Pin, GPIO_PIN_SET)

// ============================================================
// 灵敏度数组
// ============================================================
static const float ACCEL_SCALE[] = {1024.0f, 2048.0f, 4096.0f, 8192.0f, 16384.0f};
static const float GYRO_SCALE[]  = {8.2f, 16.4f, 32.8f, 65.5f, 131.0f, 262.0f, 524.3f, 1048.6f, 2097.2f};
/* 修改：使用单精度转换常量，避免M_PI(double)在Cortex-M3上引入双精度运算。 */
#define RAD_TO_DEG 57.2957795f
/* 修改：校准后仍处于该范围内的角速度视为静止噪声，防止yaw缓慢积分漂移。 */
#define GYRO_Z_DEADBAND 0.05f

// ============================================================
// 内部状态
// ============================================================
static float g_yaw = 0.0f;
static uint32_t g_last_tick = 0;

// ============================================================
// SPI读写
// ============================================================

HAL_StatusTypeDef SPI_ReadReg(uint8_t reg, uint8_t *p)
{
    uint8_t tx[2] = {(reg & 0x7F) | 0x80, 0x00};
    uint8_t rx[2] = {0, 0};

    ICM_CS_LOW();
    HAL_StatusTypeDef status = HAL_SPI_TransmitReceive(&hspi1, tx, rx, 2, HAL_MAX_DELAY);
    ICM_CS_HIGH();

    if (status == HAL_OK && p != NULL) {
        *p = rx[1];
    }
    return status;
}

HAL_StatusTypeDef SPI_WriteReg(uint8_t reg, uint8_t val)
{
    uint8_t tx[2] = {reg & 0x7F, val};

    ICM_CS_LOW();
    HAL_StatusTypeDef status = HAL_SPI_Transmit(&hspi1, tx, 2, HAL_MAX_DELAY);
    ICM_CS_HIGH();

    return status;
}

HAL_StatusTypeDef SPI_ReadRegs(uint8_t reg, uint8_t *pBuf, uint16_t len)
{
    uint8_t tx = (reg & 0x7F) | 0x80;
    HAL_StatusTypeDef status;

    ICM_CS_LOW();
    status = HAL_SPI_Transmit(&hspi1, &tx, 1, HAL_MAX_DELAY);
    if (status == HAL_OK) {
        status = HAL_SPI_Receive(&hspi1, pBuf, len, HAL_MAX_DELAY);
    }
    ICM_CS_HIGH();

    /* 修改：把SPI错误返回给上层，禁止使用未成功读取的FIFO数据。 */
    return status;
}

// ============================================================
// 初始化
// ============================================================

uint8_t ICM_Init(void)
{
    uint8_t whoami = 0;
    int retry;

    HAL_Delay(50);
    for (retry = 0; retry < 5; retry++) {
        SPI_ReadReg(0x72, &whoami);
        if (whoami == 0xE9 || whoami == 0xEA) break;
        HAL_Delay(10);
    }
    if (whoami != 0xE9 && whoami != 0xEA) return 0;

    /*
     * 修改：PWR_MGMT0的GYRO_MODE位于[3:2]，ACCEL_MODE位于[1:0]。
     * 原来的0x33使GYRO_MODE=00，陀螺仪实际一直关闭；0x0F将两者都设为Low Noise模式。
     */
    if (SPI_WriteReg(0x10, 0x0F) != HAL_OK) return 0;
    HAL_Delay(50);

    if (SPI_WriteReg(0x1B, 0x18) != HAL_OK) return 0;
    if (SPI_WriteReg(0x1C, 0x18) != HAL_OK) return 0;

    /*
     * 修改：先保持FIFO为Bypass并关闭FIFO接口，再清空旧数据。
     * 原来的FIFO_CONFIG0=0x07使FIFO_MODE[7:6]=00，实际一直处于禁用状态。
     */
    if (SPI_WriteReg(0x21, 0x00) != HAL_OK) return 0;
    if (SPI_WriteReg(0x1D, 0x07) != HAL_OK) return 0;
    if (SPI_WriteReg(0x20, 0x80) != HAL_OK) return 0;

    /* 修改：当前使用定时器轮询，不需要FIFO水位中断，因此关闭水位阈值。 */
    if (SPI_WriteReg(0x1E, 0x00) != HAL_OK) return 0;
    if (SPI_WriteReg(0x1F, 0x00) != HAL_OK) return 0;

    /* 修改：0x47开启2KB Stream FIFO，0x07开启Accel、Gyro和FIFO写入接口。 */
    if (SPI_WriteReg(0x1D, 0x47) != HAL_OK) return 0;
    if (SPI_WriteReg(0x21, 0x07) != HAL_OK) return 0;

    if (SPI_WriteReg(0x16, 0x02) != HAL_OK) return 0;
    if (SPI_WriteReg(0x18, 0x04) != HAL_OK) return 0;

    g_yaw = 0.0f;
    g_last_tick = HAL_GetTick();

    return 1;
}

/*
 * 修改：在TIM1启动前采集静止状态下的Z轴角速度并计算平均零偏。
 * 增加超时判断，避免FIFO没有数据时程序永久停在校准循环中。
 */
uint8_t ICM_CalibrateGyroZ(ComplementaryFilter_t *filter, uint16_t sample_count)
{
    if (filter == NULL || sample_count == 0) return 0;

    float gyro_z_sum = 0.0f;
    uint16_t valid_count = 0;
    uint32_t start_tick = HAL_GetTick();
    uint32_t timeout = (uint32_t)sample_count * 20U + 1000U;

    while (valid_count < sample_count) {
        ICM_Physical_t temp_phys;

        if (ICM_ReadLatest(NULL, &temp_phys, NULL)) {
            gyro_z_sum += temp_phys.gz;
            valid_count++;
        }

        if ((HAL_GetTick() - start_tick) > timeout) {
            return 0;
        }

        HAL_Delay(1);
    }

    filter->gyro_z_bias = gyro_z_sum / (float)valid_count;
    filter->yaw = 0.0f;
    g_yaw = 0.0f;
    g_last_tick = HAL_GetTick();

    return 1;
}

// ============================================================
// 原始值 → 物理值
// ============================================================

static void RawToPhysical(const ICM_Raw_t *raw, ICM_Physical_t *phys, float dt)
{
    float accel_scale = ACCEL_SCALE[ACCEL_FS_SEL];
    float gyro_scale  = GYRO_SCALE[GYRO_FS_SEL];

    phys->ax = (float)raw->accel_x / accel_scale;
    phys->ay = (float)raw->accel_y / accel_scale;
    phys->az = (float)raw->accel_z / accel_scale;

    phys->gx = (float)raw->gyro_x / gyro_scale;
    phys->gy = (float)raw->gyro_y / gyro_scale;
    phys->gz = (float)raw->gyro_z / gyro_scale;

    phys->temp = (float)raw->temp / 2.0f + 25.0f;
    phys->dt = dt;
}

// ============================================================
// 物理值 → 欧拉角
// ============================================================

static void PhysicalToEuler(const ICM_Physical_t *phys, ICM_Euler_t *euler)
{
    float az = (phys->az == 0.0f) ? 0.001f : phys->az;

    euler->pitch = atan2f(-phys->ax, sqrtf(phys->ay*phys->ay + phys->az*phys->az)) * RAD_TO_DEG;
    euler->roll  = atan2f(phys->ay, az) * RAD_TO_DEG;

    g_yaw += phys->gz * phys->dt;
    while (g_yaw > 180.0f)  g_yaw -= 360.0f;
    while (g_yaw < -180.0f) g_yaw += 360.0f;
    euler->yaw = g_yaw;
}

/*
 * 修改：ICM45686上电默认使用小端格式，FIFO中的16位字段按低字节在前传输。
 * 显式组合字节，避免直接强转结构体产生端序或对齐问题。
 */
static int16_t BytesToInt16LE(uint8_t low, uint8_t high)
{
    return (int16_t)(((uint16_t)high << 8) | (uint16_t)low);
}

// ============================================================
// 读取最新数据
// ============================================================

uint8_t ICM_ReadLatest(ICM_Raw_t *raw, ICM_Physical_t *phys, ICM_Euler_t *euler)
{
    uint8_t buffer[FIFO_PACKET_SIZE] = {0};
    uint8_t count_0 = 0;
    uint8_t count_1 = 0;

    /* 修改：SPI读取失败时立即返回，避免未初始化计数造成误判。 */
    if (SPI_ReadReg(0x12, &count_0) != HAL_OK) return 0;
    if (SPI_ReadReg(0x13, &count_1) != HAL_OK) return 0;

    /* 修改：FIFO count同样遵循芯片默认小端格式，0x12为低字节、0x13为高字节。 */
    uint16_t count = ((uint16_t)count_1 << 8) | (uint16_t)count_0;

    /*
     * 修改：ICM45686的FIFO_COUNT表示可用数据包数量，不是FIFO字节数。
     * 原来的count < 16会丢弃正常的第1个数据包，导致上层标志位永远不能置1。
     */
    if (count == 0) return 0;

    if (SPI_ReadRegs(0x14, buffer, FIFO_PACKET_SIZE) != HAL_OK) return 0;

    /* 修改：成功取得完整数据包后再计算dt，保证陀螺仪积分使用真实采样间隔。 */
    uint32_t now = HAL_GetTick();
    float dt = (float)(now - g_last_tick) / 1000.0f;
    g_last_tick = now;
    if (dt > 0.1f || dt < 0.0001f) dt = 0.005f;

    ICM_Raw_t temp_raw;
    /* buffer[0]是FIFO包头，后续16位字段按默认小端顺序显式解包。 */
    temp_raw.accel_x = BytesToInt16LE(buffer[1], buffer[2]);
    temp_raw.accel_y = BytesToInt16LE(buffer[3], buffer[4]);
    temp_raw.accel_z = BytesToInt16LE(buffer[5], buffer[6]);
    temp_raw.gyro_x  = BytesToInt16LE(buffer[7], buffer[8]);
    temp_raw.gyro_y  = BytesToInt16LE(buffer[9], buffer[10]);
    temp_raw.gyro_z  = BytesToInt16LE(buffer[11], buffer[12]);
    temp_raw.temp = (int8_t)buffer[13];
    temp_raw.timestamp = ((uint16_t)buffer[15] << 8) | (uint16_t)buffer[14];

    if (raw) {
        memcpy(raw, &temp_raw, sizeof(ICM_Raw_t));
    }

    ICM_Physical_t temp_phys;
    RawToPhysical(&temp_raw, &temp_phys, dt);

    if (phys) {
        memcpy(phys, &temp_phys, sizeof(ICM_Physical_t));
    }

    ICM_Euler_t temp_euler;
    PhysicalToEuler(&temp_phys, &temp_euler);

    if (euler) {
        memcpy(euler, &temp_euler, sizeof(ICM_Euler_t));
    }

    return 1;
}

// ============================================================
// ★★★ 互补滤波 ★★★
// ============================================================

void Complementary_Init(ComplementaryFilter_t *filter, float alpha)
{
    if (filter == NULL) return;
    filter->alpha = alpha;
    filter->pitch = 0.0f;
    filter->roll = 0.0f;
    filter->yaw = 0.0f;
    filter->pitch_raw = 0.0f;
    filter->roll_raw = 0.0f;
    /* 修改：初始化时先清零，随后由ICM_CalibrateGyroZ写入实测零偏。 */
    filter->gyro_z_bias = 0.0f;
    filter->initialized = 0;
}

void Complementary_Update(ComplementaryFilter_t *filter,
                          float ax, float ay, float az,
                          float gx, float gy, float gz,
                          float dt)
{
    if (filter == NULL) return;

    float az_safe = (az == 0.0f) ? 0.001f : az;

    // 从加速度计算角度
    float accel_pitch = atan2f(-ax, sqrtf(ay*ay + az*az)) * RAD_TO_DEG;
    float accel_roll  = atan2f(ay, az_safe) * RAD_TO_DEG;

    filter->pitch_raw = accel_pitch;
    filter->roll_raw = accel_roll;

    // 首次运行直接赋值
    if (!filter->initialized) {
        filter->pitch = accel_pitch;
        filter->roll = accel_roll;
        filter->yaw = 0.0f;
        filter->initialized = 1;
        return;
    }

    // 陀螺仪积分
    float gyro_pitch = filter->pitch + gx * dt;
    float gyro_roll  = filter->roll  + gy * dt;
    /* 修改：yaw积分前减去静态零偏，避免传感器静止时角度持续增长。 */
    float corrected_gz = gz - filter->gyro_z_bias;
    if (fabsf(corrected_gz) < GYRO_Z_DEADBAND) {
        corrected_gz = 0.0f;
    }

    float gyro_yaw   = filter->yaw   + corrected_gz * dt;

    // 互补融合
    float alpha = filter->alpha;
    filter->pitch = (1.0f - alpha) * accel_pitch + alpha * gyro_pitch;
    filter->roll  = (1.0f - alpha) * accel_roll  + alpha * gyro_roll;
    filter->yaw   = gyro_yaw;

    // 归一化
    while (filter->yaw > 180.0f)  filter->yaw -= 360.0f;
    while (filter->yaw < -180.0f) filter->yaw += 360.0f;

    /* 修改：极小负数格式化后会显示-0.00，这里统一规范为正零。 */
    if (fabsf(filter->yaw) < 0.005f) {
        filter->yaw = 0.0f;
    }
}

void Complementary_Reset(ComplementaryFilter_t *filter)
{
    if (filter == NULL) return;
    filter->pitch = 0.0f;
    filter->roll = 0.0f;
    filter->yaw = 0.0f;
    filter->initialized = 0;
}

// ============================================================
// ★★★ 带滤波的数据读取 ★★★
// ============================================================

uint8_t ICM_ReadFiltered(ComplementaryFilter_t *filter, ICM_Physical_t *phys)
{
    if (filter == NULL) return 0;

    ICM_Physical_t temp_phys;
    /* 修改：读取失败时直接返回，禁止未初始化物理量进入滤波器并产生NaN。 */
    if (!ICM_ReadLatest(NULL, &temp_phys, NULL)) {
        return 0;
    }

    Complementary_Update(filter,
                         temp_phys.ax, temp_phys.ay, temp_phys.az,
                         temp_phys.gx, temp_phys.gy, temp_phys.gz,
                         temp_phys.dt);

    if (phys) {
        memcpy(phys, &temp_phys, sizeof(ICM_Physical_t));
    }

    return 1;
}

// ============================================================
// Yaw管理
// ============================================================

void ICM_ResetYaw(void)
{
    g_yaw = 0.0f;
}

void ICM_SetYaw(float yaw)
{
    g_yaw = yaw;
}

float ICM_GetYaw(void)
{
    return g_yaw;
}

//数据采集处理零漂
void ICM_Bias(ICM_Bias_t *bias, uint16_t sample_count, ICM_Physical_t *physical) {
    float gx_sum = 0.0f;
    float gy_sum = 0.0f;
    float gz_sum = 0.0f;
    uint16_t valid_count = 0;

    HAL_Delay(100);

    while (valid_count < sample_count) {
        ICM_Physical_t physical;

        gx_sum += physical.gx;
        gy_sum += physical.gy;
        gz_sum += physical.gz;
        ++valid_count;
    }

    bias->gx = gx_sum / (float)valid_count;
    bias->gy = gy_sum / (float)valid_count;
    bias->gz = gz_sum / (float)valid_count;

    physical->gx -= bias->gx;
    physical->gy -= bias->gy;
    physical->gz -= bias->gz;
}










