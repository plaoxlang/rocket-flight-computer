#ifndef TEST_COMMUNICATION_UNDER_LOAD_H
#define  TEST_COMMUNICATION_UNDER_LOAD_H

#include "mpu6050.h"

#define MEASUREMENT_PERIOD_MS 10U
#define MEASUREMENT_TOTAL_TIME_MS 60000U

typedef struct {
    uint32_t successful_reads;
    uint32_t failed_reads;
    uint32_t total_reads;
} Communication_Results;

void Test_Communication_Under_Load(MPU6050 *imu);

#endif