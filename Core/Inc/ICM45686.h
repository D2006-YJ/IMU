#ifndef __ICM45686_H
#define __ICM45686_H

#include "stm32f1xx_hal.h"
#include <stdint.h>

// ============================================================
// 量程配置
// ============================================================
#define ACCEL_FS_SEL        1
#define GYRO_FS_SEL         1

// ============================================================
// FIFO包大小
// ============================================================
#define FIFO_PACKET_SIZE    16

// ============================================================
// 数据结构
// ============================================================

typedef struct {
    int16_t accel_x;
    int16_t accel_y;
    int16_t accel_z;
    int16_t gyro_x;
    int16_t gyro_y;
    int16_t gyro_z;
    int8_t  temp;
    uint16_t timestamp;
} ICM_Raw_t;

typedef struct {
    float gx;
    float gy;
    float gz;
}ICM_Bias_t;

typedef struct {
    float ax;
    float ay;
    float az;
    float gx;
    float gy;
    float gz;
    float temp;
    float dt;
} ICM_Physical_t;

typedef struct {
    float pitch;
    float roll;
    float yaw;
} ICM_Euler_t;

// ★★★ 互补滤波器结构体 ★★★
typedef struct {
    float alpha;        // 权重系数
    float pitch;        // 滤波后俯仰角
    float roll;         // 滤波后横滚角
    float yaw;          // 滤波后偏航角
    float pitch_raw;    // 原始加速度计俯仰角
    float roll_raw;     // 原始加速度计横滚角
    /* 修改：保存Z轴陀螺仪静态零偏，用于抑制yaw静止漂移。 */
    float gyro_z_bias;
    uint8_t initialized;
} ComplementaryFilter_t;

// FIFO原始包
typedef struct {
    uint8_t  header;
    int16_t  accel_x;
    int16_t  accel_y;
    int16_t  accel_z;
    int16_t  gyro_x;
    int16_t  gyro_y;
    int16_t  gyro_z;
    int8_t   temp;
    uint16_t timestamp;
} __attribute__((packed)) ICM_FIFO_Packet_t;

// ============================================================
// ★★★ 函数声明 (正确的声明格式) ★★★
// ============================================================

// ----- 底层SPI -----
HAL_StatusTypeDef SPI_ReadReg(uint8_t reg, uint8_t *p);
HAL_StatusTypeDef SPI_WriteReg(uint8_t reg, uint8_t val);
/* 修改：返回HAL状态，避免批量读取失败后继续解析无效数据。 */
HAL_StatusTypeDef SPI_ReadRegs(uint8_t reg, uint8_t *pBuf, uint16_t len);

// ----- 初始化 -----
uint8_t ICM_Init(void);
/* 修改：启动定时器前保持传感器静止，通过多次采样计算Z轴零偏。 */
uint8_t ICM_CalibrateGyroZ(ComplementaryFilter_t *filter, uint16_t sample_count);

// ----- 数据读取 -----
uint8_t ICM_ReadLatest(ICM_Raw_t *raw, ICM_Physical_t *phys, ICM_Euler_t *euler);

// ----- Yaw管理 -----
void ICM_ResetYaw(void);
void ICM_SetYaw(float yaw);
float ICM_GetYaw(void);

// ★★★ 互补滤波 (结构体版本) ★★★
void Complementary_Init(ComplementaryFilter_t *filter, float alpha);
void Complementary_Update(ComplementaryFilter_t *filter,
                          float ax, float ay, float az,
                          float gx, float gy, float gz,
                          float dt);
void Complementary_Reset(ComplementaryFilter_t *filter);

// ★★★ 带滤波的数据读取 ★★★
uint8_t ICM_ReadFiltered(ComplementaryFilter_t *filter, ICM_Physical_t *phys);

#endif
