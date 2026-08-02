#include "ImuKalman.h"
#include <stddef.h>

#define ACCEL_PROCESS_VARIANCE 0.0001f
#define ACCEL_MEASUREMENT_VARIANCE 0.0025f

#define GYRO_PROCESS_VARIANCE       0.001f
#define GYRO_MEASUREMENT_VARIANCE   0.04f

#define KALMAN_INITIAL_COVARIANCE   1.0f

void ImuKalmann_Init(ImuKalman_t *filter) {
    Kalman_Init(&filter->ax,ACCEL_PROCESS_VARIANCE,ACCEL_MEASUREMENT_VARIANCE,KALMAN_INITIAL_COVARIANCE);
    Kalman_Init(&filter->ay,ACCEL_PROCESS_VARIANCE,ACCEL_MEASUREMENT_VARIANCE,KALMAN_INITIAL_COVARIANCE);
    Kalman_Init(&filter->az,ACCEL_PROCESS_VARIANCE,ACCEL_MEASUREMENT_VARIANCE,KALMAN_INITIAL_COVARIANCE);
    Kalman_Init(&filter->gx,GYRO_PROCESS_VARIANCE,GYRO_MEASUREMENT_VARIANCE,KALMAN_INITIAL_COVARIANCE);
    Kalman_Init(&filter->gy,GYRO_PROCESS_VARIANCE,GYRO_MEASUREMENT_VARIANCE,KALMAN_INITIAL_COVARIANCE);
    Kalman_Init(&filter->gz,GYRO_PROCESS_VARIANCE,GYRO_MEASUREMENT_VARIANCE,KALMAN_INITIAL_COVARIANCE);
}

void ImuKalman_Updata(ImuKalman_t *filter, const ICM_Physical_t *input, ICM_Physical_t *output) {
    ICM_Physical_t temp;
    
    temp = *input;

    temp.ax = Kalman_Updata(&filter->ax,input->ax);
    temp.ay = Kalman_Updata(&filter->ay,input->ay);
    temp.az = Kalman_Updata(&filter->az,input->az);
    temp.gx = Kalman_Updata(&filter->gx,input->gx);
    temp.gy = Kalman_Updata(&filter->gy,input->gy);
    temp.gz = Kalman_Updata(&filter->gz,input->gz);

    *output = temp;
}






