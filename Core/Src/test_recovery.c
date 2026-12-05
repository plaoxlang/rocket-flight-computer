#include "test_recovery"
#include <stdio.h>

#define MAX_CONSECUTIVE_ERRORS 3

HAL_StatusTypeDef test_recovery(MPU6050 *imu) {
    HAL_StatusTypeDef read_status, init_status;

    if(imu == NULL || imu->i2c == NULL) {
        return HAL_ERROR;
    }

    int read_errors = 0;

    read_status = MPU6050_Read(imu);
    if(read_status != HAL_OK) {
        printf("Initial sensor read failure\r\n")
        return read_status;
    }

    printf("Disconnect SCL or SDA\r\n");
    HAL_Delay(10000);

    read_status = MPU6050_Read(imu);
    if(read_status == HAL_OK) {
        return HAL_ERROR;
    }

    printf("Reconnect the wire\r\n");
    HAL_Delay(10000);

    init_status = HAL_I2C_DeInit(imu->i2c);
    if(init_status != HAL_OK) {
        printf("I2C deinit failed");
        return init_status;
    }

    init_status = HAL_I2c_Init(imu->i2c);
    if(init_status != HAL_OK) {
        printf("I2C init failed");
        return init_status;
    }

    for (int attempt = 0; attempt < MAX_READ_ATTEMPTS; attempt++) {
        status = MPU6050_Read(imu);

        if (status == HAL_OK) {
            printf("Communication recovered\r\n");
            return HAL_OK;
        }

        HAL_Delay(10);
    }

    printf("Recovery failed after %d attempts\r\n", MAX_READ_ATTEMPTS);
    return status;
}