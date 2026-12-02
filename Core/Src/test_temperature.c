#include "test_temperature.h"
#include <stdio.h>

HAL_StatusTypeDef Test_Temperature(MPU6050 *imu, float temp_arr[], size_t len) {
    int consecutive_errors = 0;
    size_t i = 0;

    while(i < len) {
        HAL_StatusTypeDef status = MPU6050_Read(imu);

        if(status != HAL_OK) {
            if(++consecutive_errors > TEMP_MAX_READ_ERRORS) {
                printf("Too many consecutive read errors, aborting\r\n");
                return status;
            }
            HAL_Delay(10);
            continue;
        }

        consecutive_errors = 0;
        temp_arr[i++] = imu->data.temperature_c;
        HAL_Delay(10);

        return HAL_OK;
    }
}