#include "test_communication_under_load.h"

void Test_Communication_Under_Load(MPU6050 *imu) {
    HAL_StatusTypeDef status;
    uint32_t initial_time = HAL_GetTick();
    uint32_t current_time = initial_time;
    uint32_t previous_read_time = initial_time;
    
    Communication_Results results = {0};

    while((current_time - initial_time) < MEASUREMENT_TOTAL_TIME_MS) {
        current_time = HAL_GetTick();
        if((uint32_t)(current_time - previous_read_time) < MEASUREMENT_PERIOD_MS) {
            continue;
        }

        previous_read_time += MEASUREMENT_PERIOD_MS;
        results.total_reads++;

        status = MPU6050_Read(imu);
        if(status != HAL_OK) {
            results.failed_reads++;
        } else {
            results.successful_reads++;
        }

        if((uint32_t)(current_time - previous_read_time) >= MEASUREMENT_PERIOD_MS) {
            previous_read_time = current_time;
        }
        
        current_time = HAL_GetTick();
    }
}

