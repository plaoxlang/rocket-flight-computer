#ifndef TEST_TEMPERATURE_H_
#define TEST_TEMPERATURE_H_

#include "mpu6050.h"

#define TEMP_TEST_ITERS 1000
#define MAX_READ_ERRORS 10
#define TEMP_MAX_READ_ERRORS 10

HAL_StatusTypeDef Test_Temperature(MPU6050 *imu, float temp_arr[], size_t len);

#endif

