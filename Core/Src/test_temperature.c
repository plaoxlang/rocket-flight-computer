#include "test_temperature.h"
#include <stdio.h>

void Test_Temperature(MPU6050 *imu, float temp_arr[], int temp_arr_size) {
    HAL_StatusTypeDef status;
    int read_errors = 0;
    int i = 0;

    while(i < TEMP_TEST_ITERS) {
        if(read_errors > 10) {
            for(int j = 0; j < i; j++) {
                temp_arr[j] = 0;
            }
            printf("The number of errors is more than 10, aborting");
            return;
        }

        status = MPU6050_Read(imu);
        if(status != HAL_OK) {
            read_errors++;
            continue;
        }
        
        temp_arr[i] = imu->data.temperature.c;

        i++;
    }
}