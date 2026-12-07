#ifndef GYRO_MEASUREMENTS_H
#define GYRO_MEASUREMENTS_H

#include "mpu6050.h"

#define GYRO_MEASUR_ITERS 1000

typedef struct {
    float gyro_x_samples_dps[GYRO_MEASUR_ITERS];
    float gyro_y_samples_dps[GYRO_MEASUR_ITERS];
    float gyro_z_samples_dps[GYRO_MEASUR_ITERS];
} Gyro_Samples;

typedef struct {
    float mean_gyro_x;
    float mean_gyro_y;
    float mean_gyro_z;
} Gyro_Mean;

typedef struct {
    float std_dev_gyro_x;
    float std_dev_gyro_y;
    float std_dev_gyro_z;
} Gyro_StdDev;

int collect_gyro_measurements(MPU6050 *imu);
Gyro_Mean calculate_mean(Gyro_Samples *samples);

#endif
