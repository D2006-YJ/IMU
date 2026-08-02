#include "Motor.h"

#include <math.h>
#include <stddef.h>

/*
 * 检查模型配置是否合法。
 *
 * isfinite() 用于排除 NaN 和正负无穷。
 * 方差不能为负数。
 */
static int motion_config_is_valid(
    const MotionModelConfig *config)
{
    if (config == NULL) {
        return 0;
    }

    return isfinite(config->sample_time) &&
           isfinite(config->acceleration_variance) &&
           isfinite(config->position_measurement_variance) &&
           config->sample_time > 0.0 &&
           config->acceleration_variance >= 0.0 &&
           config->position_measurement_variance > 0.0;
}

/*
 * 创建位置、速度运动模型。
 *
 * 状态：
 * x = [位置, 速度]^T
 *
 * 控制输入：
 * u = [加速度]
 *
 * 测量：
 * z = [位置]
 */
KalmanStatus_t motion_model_create(
    const MotionModelConfig *config,
    MotionModel *model)
{
    MotionModel temporary = {0};

    double dt;
    double dt2;
    double dt3;
    double dt4;
    double acceleration_variance;

    if (config == NULL || model == NULL) {
        return KALMAN_ERROR_NULL_POINTER;
    }

    if (!motion_config_is_valid(config)) {
        return KALMAN_ERROR_INVALID_ARGUMENT;
    }

    dt = config->sample_time;
    dt2 = dt * dt;
    dt3 = dt2 * dt;
    dt4 = dt3 * dt;

    acceleration_variance =
        config->acceleration_variance;

    /*
     * 状态转移矩阵：
     *
     * position(k) = position(k-1) + velocity(k-1)*dt
     * velocity(k) = velocity(k-1)
     *
     *     [1  dt]
     * F = [0   1]
     */
    temporary.process.F =
        matrix_zero(MOTION_STATE_COUNT,
                    MOTION_STATE_COUNT);

    temporary.process.F
        .data[MOTION_STATE_POSITION]
             [MOTION_STATE_POSITION] = 1.0;

    temporary.process.F
        .data[MOTION_STATE_POSITION]
             [MOTION_STATE_VELOCITY] = dt;

    temporary.process.F
        .data[MOTION_STATE_VELOCITY]
             [MOTION_STATE_VELOCITY] = 1.0;

    /*
     * 控制矩阵：
     *
     * position 增量 = 0.5*a*dt^2
     * velocity 增量 = a*dt
     *
     *     [0.5*dt^2]
     * B = [   dt    ]
     */
    temporary.process.B =
        matrix_zero(MOTION_STATE_COUNT, 1U);

    temporary.process.B
        .data[MOTION_STATE_POSITION][0] =
            0.5 * dt2;

    temporary.process.B
        .data[MOTION_STATE_VELOCITY][0] =
            dt;

    /*
     * 过程噪声协方差：
     *
     * Q = sigma_a^2 *
     *
     * [dt^4/4  dt^3/2]
     * [dt^3/2  dt^2  ]
     *
     * 表示每个采样周期内存在一个固定的随机加速度。
     */
    temporary.process.Q =
        matrix_zero(MOTION_STATE_COUNT,
                    MOTION_STATE_COUNT);

    temporary.process.Q
        .data[MOTION_STATE_POSITION]
             [MOTION_STATE_POSITION] =
            0.25 * dt4 * acceleration_variance;

    temporary.process.Q
        .data[MOTION_STATE_POSITION]
             [MOTION_STATE_VELOCITY] =
            0.5 * dt3 * acceleration_variance;

    temporary.process.Q
        .data[MOTION_STATE_VELOCITY]
             [MOTION_STATE_POSITION] =
            0.5 * dt3 * acceleration_variance;

    temporary.process.Q
        .data[MOTION_STATE_VELOCITY]
             [MOTION_STATE_VELOCITY] =
            dt2 * acceleration_variance;

    /*
     * 测量矩阵：
     *
     * 传感器只测量位置：
     *
     * H = [1  0]
     */
    temporary.measurement.H =
        matrix_zero(1U, MOTION_STATE_COUNT);

    temporary.measurement.H
        .data[0][MOTION_STATE_POSITION] = 1.0;

    /*
     * 位置传感器噪声协方差：
     *
     * R = [位置测量方差]
     */
    temporary.measurement.R =
        matrix_zero(1U, 1U);

    temporary.measurement.R.data[0][0] =
        config->position_measurement_variance;

    /*
     * 所有矩阵构造完毕后一次性写回，
     * 避免失败时留下不完整模型。
     */
    *model = temporary;

    return KALMAN_OK;
}

/*
 * 根据运动模型和本周期加速度构造预测输入：
 *
 * x(k) = F*x(k-1) + B*u(k)
 */
KalmanStatus_t motion_model_make_prediction_input(
    const MotionModel *model,
    double acceleration,
    kalmanPrediction_t *output)
{
    kalmanPrediction_t temporary = {0};

    if (model == NULL || output == NULL) {
        return KALMAN_ERROR_NULL_POINTER;
    }

    if (!isfinite(acceleration)) {
        return KALMAN_ERROR_INVALID_ARGUMENT;
    }

    /* 模型矩阵直接复用，控制向量只保存本周期的加速度。 */
    temporary.model = model->process;
    temporary.control = matrix_zero(1U, 1U);

    if (temporary.control.rows == 0U) {
        return KALMAN_ERROR_MATRIX_OPERATION;
    }

    temporary.control.data[0][0] = acceleration;
    *output = temporary;

    return KALMAN_OK;
}

/*
 * 根据位置传感器读数构造测量更新输入：
 *
 * z(k) = H*x(k) + v(k)
 */
KalmanStatus_t motion_model_make_update_input(
    const MotionModel *model,
    double measured_position,
    KalmanUpdateModel_t *output)
{
    KalmanUpdateModel_t temporary = {0};

    if (model == NULL || output == NULL) {
        return KALMAN_ERROR_NULL_POINTER;
    }

    if (!isfinite(measured_position)) {
        return KALMAN_ERROR_INVALID_ARGUMENT;
    }

    /* 测量模型直接复用，control 在更新阶段表示测量向量 z。 */
    temporary.model = model->measurement;
    temporary.control = matrix_zero(1U, 1U);

    if (temporary.control.rows == 0U) {
        return KALMAN_ERROR_MATRIX_OPERATION;
    }

    temporary.control.data[0][0] = measured_position;
    *output = temporary;

    return KALMAN_OK;
}

/*
 * 构造位置、速度滤波器的初始状态：
 *
 * x0 = [position, velocity]^T
 * P0 = diag(position_variance, velocity_variance)
 */
KalmanStatus_t motion_model_create_initial_state(
    double position,
    double velocity,
    double position_variance,
    double velocity_variance,
    Matrix_t *initial_state,
    Matrix_t *initial_covariance)
{
    Matrix_t temporary_state;
    Matrix_t temporary_covariance;

    if (initial_state == NULL || initial_covariance == NULL) {
        return KALMAN_ERROR_NULL_POINTER;
    }

    /* 状态值必须有限，方差不能为负数。 */
    if (!isfinite(position) ||
        !isfinite(velocity) ||
        !isfinite(position_variance) ||
        !isfinite(velocity_variance) ||
        position_variance < 0.0 ||
        velocity_variance < 0.0) {
        return KALMAN_ERROR_INVALID_ARGUMENT;
    }

    temporary_state = matrix_zero(MOTION_STATE_COUNT, 1U);
    temporary_covariance = matrix_zero(
        MOTION_STATE_COUNT,
        MOTION_STATE_COUNT
    );

    if (temporary_state.rows == 0U ||
        temporary_covariance.rows == 0U) {
        return KALMAN_ERROR_MATRIX_OPERATION;
    }

    temporary_state.data[MOTION_STATE_POSITION][0] = position;
    temporary_state.data[MOTION_STATE_VELOCITY][0] = velocity;

    temporary_covariance
        .data[MOTION_STATE_POSITION]
             [MOTION_STATE_POSITION] = position_variance;
    temporary_covariance
        .data[MOTION_STATE_VELOCITY]
             [MOTION_STATE_VELOCITY] = velocity_variance;

    /* 两个矩阵全部构造完成后再一次性写回。 */
    *initial_state = temporary_state;
    *initial_covariance = temporary_covariance;

    return KALMAN_OK;
}
