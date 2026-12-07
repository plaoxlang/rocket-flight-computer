#ifndef TEST_RECOVERY_H
#define TEST_RECOVERY_H

#include "mpu6050.h"

#define MAX_READ_ATTEMPTS 10

HAL_StatusTypeDef test_recovery(MPU6050 *imu);

#endif
