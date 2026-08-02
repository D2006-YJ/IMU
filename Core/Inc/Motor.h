/* motion_model.h */
#ifndef MOTION_MODEL_H
#define MOTION_MODEL_H

#include "Kalman.h"

/* 状态向量中各元素的下标。 */
typedef enum {
    MOTION_STATE_POSITION = 0,
    MOTION_STATE_VELOCITY = 1,
    MOTION_STATE_COUNT = 2
} MotionStateIndex;

/*
 * 运动模型的可调参数。
 *
 * sample_time：
 *   采样周期 dt，单位为秒。
 *
 * acceleration_variance：
 *   未知随机加速度的方差 sigma_a^2。
 *   数值越大，滤波器越不相信匀速运动模型。
 *
 * position_measurement_variance：
 *   位置传感器的测量噪声方差 R。
 *   数值越大，滤波器越不相信位置测量。
 */
typedef struct {
    double sample_time;
    double acceleration_variance;
    double position_measurement_variance;
} MotionModelConfig;

/*
 * 本场景所需的完整模型。
 *
 * process：
 *   包含 F、B、Q，用于预测。
 *
 * measurement：
 *   包含 H、R，用于位置测量更新。
 */
typedef struct {
    KalmanProcessModel_t process;
    KalmanMeasurementModel_t measurement;
} MotionModel;

/*
 * 创建“位置 + 速度”模型。
 *
 * 状态：
 *
 * x = [位置, 速度]^T
 *
 * 控制输入：
 *
 * u = [加速度]
 *
 * 测量：
 *
 * z = [位置]
 */
KalmanStatus_t motion_model_create(
    const MotionModelConfig *config,
    MotionModel *model
);

/*
 * 根据当前模型和加速度，构造预测输入。
 *
 * output 内部包含：
 *   F、B、Q 和控制向量 u。
 */
KalmanStatus_t motion_model_make_prediction_input(
    const MotionModel *model,
    double acceleration,
    kalmanPrediction_t *output
);

/*
 * 根据当前位置测量值构造更新输入。
 *
 * output 内部包含：
 *   H、R 和测量向量 z。
 */
KalmanStatus_t motion_model_make_update_input(
    const MotionModel *model,
    double measured_position,
    KalmanUpdateModel_t *output
);

/*
 * 创建初始滤波器状态。
 *
 * position：
 *   初始位置估计。
 *
 * velocity：
 *   初始速度估计。
 *
 * position_variance：
 *   初始位置估计的误差方差。
 *
 * velocity_variance：
 *   初始速度估计的误差方差。
 */
KalmanStatus_t motion_model_create_initial_state(
    double position,
    double velocity,
    double position_variance,
    double velocity_variance,
    Matrix_t *initial_state,
    Matrix_t *initial_covariance
);

#endif