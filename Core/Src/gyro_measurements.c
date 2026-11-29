#include "gyro_measurements.h"
#include <math.h>

/**
 * @brief Collects mesurements of the gyroscope and stores them
 * @param imu MPU6050 imu
 * @param samples Struct containing an array of the gyro samples for each axis
 * @retval 1 - there were enough reading errors; 0 - collected <GYRO_MEASUR_ITERS> samples
 */
int collect_measurements(MPU6050 *imu, Gyro_Samples *samples) {
    int collected = 0;
    int read_errors = 0;

    if(imu == NULL || samples == NULL) {
        return 1;
    }

    while(collected < GYRO_MEASUR_ITERS) {
        if(MPU6050_Read(imu) != HAL_OK) {
            read_errors++;

            if(read_errors > 99) {
                return 1;
            }

            HAL_Delay(100);
            continue;
        }

        samples->gyro_x_samples_dps[collected] = imu->data.gyro_x_dps;
        samples->gyro_y_samples_dps[collected] = imu->data.gyro_y_dps;
        samples->gyro_z_samples_dps[collected] = imu->data.gyro_z_dps;

        collected++;

        HAL_Delay(10);
    }

    return 0;
}

/**
 * @brief Calculates mean values of the gyro samples for each axis
 * @param samples Struct containing an array of the gyro samples for each axis
 * @retval Mean values of the <GYRO_MEASUR_ITERS> samples
 */
Gyro_Mean calculate_mean(Gyro_Samples *samples) {
    Gyro_Mean means = {0};

    float sum_x = 0.0f;
    float sum_y = 0.0f;
    float sum_z = 0.0f;

    for(int i = 0; i < GYRO_MEASUR_ITERS; i++) {
        sum_x += samples->gyro_x_samples_dps[i];
        sum_y += samples->gyro_y_samples_dps[i];
        sum_z += samples->gyro_z_samples_dps[i];
    }

    means.mean_gyro_x = sum_x / GYRO_MEASUR_ITERS;
    means.mean_gyro_y = sum_y / GYRO_MEASUR_ITERS;
    means.mean_gyro_z = sum_z / GYRO_MEASUR_ITERS;

    return means;
}

/**
 * @brief Calculates standart deviation for <GYRO_MEASUR_ITERS> samples of the gyroscope
 * @param samples Struct containing an array of the gyro samples for each axis
 * @retval Standart deviation for each axis
 */
Gyro_StdDev calculate_StdDev(Gyro_Samples *samples) {
    Gyro_Mean means = calculate_mean(samples);

    Gyro_StdDev std_dev = {0};

    float sum_x = 0.0f;
    float sum_y = 0.0f;
    float sum_z = 0.0f;

    float difference_x, difference_y, difference_z;

    for(int i = 0; i < GYRO_MEASUR_ITERS; i++) {
        difference_x = samples->gyro_x_samples_dps[i] - means.mean_gyro_x;
        difference_y = samples->gyro_y_samples_dps[i] - means.mean_gyro_y;
        difference_z = samples->gyro_z_samples_dps[i] - means.mean_gyro_z;

        sum_x += difference_x * difference_x;
        sum_y += difference_y * difference_y;
        sum_z += difference_z * difference_z;
    }

    std_dev.std_dev_gyro_x = sqrtf(sum_x / (float)(GYRO_MEASUR_ITERS - 1));
    std_dev.std_dev_gyro_y = sqrtf(sum_y / (float)(GYRO_MEASUR_ITERS - 1));
    std_dev.std_dev_gyro_z = sqrtf(sum_z / (float)(GYRO_MEASUR_ITERS - 1));

    return std_dev;
}