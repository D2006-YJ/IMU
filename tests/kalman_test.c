#include "Kalman.h"
#include "Motor.h"

#include <assert.h>
#include <math.h>

static int double_is_close(double left, double right)
{
    return fabs(left - right) < 1e-9;
}

int main(void)
{
    const MotionModelConfig config = {
        .sample_time = 1.0,
        .acceleration_variance = 0.0,
        .position_measurement_variance = 1.0
    };

    MotionModel model;
    kalmanPrediction_t prediction;
    KalmanUpdateModel_t update;
    KalmanFilter_t filter;
    KalmanDebug_t debug;
    Matrix_t initial_state;
    Matrix_t initial_covariance;

    assert(motion_model_create(&config, &model) == KALMAN_OK);
    assert(motion_model_create_initial_state(
        0.0,
        0.0,
        1.0,
        1.0,
        &initial_state,
        &initial_covariance
    ) == KALMAN_OK);
    assert(kalman_filter_init(
        &filter,
        &initial_state,
        &initial_covariance
    ) == KALMAN_OK);

    assert(motion_model_make_prediction_input(
        &model,
        2.0,
        &prediction
    ) == KALMAN_OK);
    assert(kalman_filter_predict(&filter, &prediction) == KALMAN_OK);

    assert(double_is_close(filter.state.x.data[0][0], 1.0));
    assert(double_is_close(filter.state.x.data[1][0], 2.0));

    assert(motion_model_make_update_input(
        &model,
        2.0,
        &update
    ) == KALMAN_OK);
    assert(kalman_filter_update(&filter, &update, &debug) == KALMAN_OK);

    assert(double_is_close(debug.Y.data[0][0], 1.0));
    assert(double_is_close(debug.S.data[0][0], 3.0));
    assert(double_is_close(debug.K.data[0][0], 2.0 / 3.0));
    assert(double_is_close(debug.K.data[1][0], 1.0 / 3.0));

    assert(double_is_close(filter.state.x.data[0][0], 5.0 / 3.0));
    assert(double_is_close(filter.state.x.data[1][0], 7.0 / 3.0));
    assert(double_is_close(filter.state.p.data[0][0], 2.0 / 3.0));
    assert(double_is_close(filter.state.p.data[0][1], 1.0 / 3.0));
    assert(double_is_close(filter.state.p.data[1][0], 1.0 / 3.0));
    assert(double_is_close(filter.state.p.data[1][1], 2.0 / 3.0));

    return 0;
}
