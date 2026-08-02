#ifndef IMU_KALMAN_H
#define IMU_KALMAN_H

#include "ICM45686.h"
#include "Kalman.h"

typedef struct {
    KalmannFilter_t ax;
    KalmannFilter_t ay;
    KalmannFilter_t az;
    KalmannFilter_t gx;
    KalmannFilter_t gy;
    KalmannFilter_t gz;
}ImuKalman_t;

#endif
