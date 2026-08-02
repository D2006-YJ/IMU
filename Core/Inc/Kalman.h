#ifndef KALMAN_H
#define KALMAN_H

#include <stdint.h>

typedef struct {
    float value;
    float covariance;
    float initial_covariance;
    float process_noise_variance;
    float measurement_noise_variance;
    uint8_t initialized;
}KalmannFilter_t;

void Kalman_Init(KalmannFilter_t *filter, float process_variance, float measurement_variance, float initial_covariance);
float Kalman_Updata(KalmannFilter_t *filter , float measurement);

#endif
