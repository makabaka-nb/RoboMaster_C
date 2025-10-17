//
// Created by ROG STRIX on 2025/10/12.
//
#include"main.h"
#include"imu.h"

IMU imu;
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim) {
    if (htim->Instance == TIM6) {
        imu.acc_calculate();
        imu.gyro_calculate();
        imu.imu_yaww_roll_pitch();
    }
}

