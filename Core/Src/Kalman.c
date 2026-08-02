#include "Kalman.h"

#include <math.h>
#include <stddef.h>

void Kalman_Init(KalmannFilter_t *filter, float process_variance, float measurement_variance, float initial_covariance) {
    filter->value = 0.0f;
    filter->covariance = initial_covariance;
    filter->initial_covariance = initial_covariance;
    filter->process_noise_variance = process_variance;
    filter->measurement_noise_variance = measurement_variance;
    filter->initialized = 0U;
}

float Kalman_Updata(KalmannFilter_t *filter , float measurement) {
    float predict_cavariance;
    float innovation;
    float innovation_covariance;
    float Kalman_K;

    if (filter->initialized == 0) {
        filter->value = measurement;
        filter->initialized = 1;

        return filter->value;
    }

    //预测协方差
    predict_cavariance = filter->covariance + filter->process_noise_variance;
    //创新
    innovation = measurement - filter->value;
    //创鑫协方差
    innovation_covariance = predict_cavariance + filter->measurement_noise_variance;
    //卡尔曼增益
    Kalman_K = predict_cavariance / innovation_covariance;
    //创新修正状态
    filter->value = Kalman_K * innovation;
    //更新协方差
    filter->covariance = (1.0f - Kalman_K) * predict_cavariance;

    return filter->value;
}





