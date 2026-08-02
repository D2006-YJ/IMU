#include "ImuKalman.h"

#include <assert.h>
#include <math.h>

int main(void)
{
    ImuKalmanConfig_t config = imu_kalman_default_config();
    ImuKalmanFilter_t filter;
    ICM_Physical_t input = {
        .ax = 0.1f,
        .ay = -0.2f,
        .az = 1.0f,
        .gx = 0.5f,
        .gy = -0.5f,
        .gz = 0.1f,
        .temp = 25.0f,
        .dt = 0.005f
    };
    ICM_Physical_t output;

    assert(imu_kalman_filter_init(&filter, &config) == KALMAN_OK);

    /* 第一帧直接建立初始状态，输出应与输入一致。 */
    assert(imu_kalman_filter_update(
        &filter,
        &input,
        &output
    ) == KALMAN_OK);
    assert(output.ax == input.ax);
    assert(output.gz == input.gz);
    assert(output.temp == input.temp);
    assert(output.dt == input.dt);

    /* 第二帧开始执行预测和测量更新，结果应位于前后测量之间。 */
    input.ax = 0.3f;
    assert(imu_kalman_filter_update(
        &filter,
        &input,
        &output
    ) == KALMAN_OK);
    assert(output.ax > 0.1f);
    assert(output.ax < 0.3f);

    input.gx = NAN;
    assert(imu_kalman_filter_update(
        &filter,
        &input,
        &output
    ) == KALMAN_ERROR_INVALID_ARGUMENT);

    return 0;
}
