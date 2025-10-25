//
// Created by ROG STRIX on 2025/10/12.
//
#include"main.h"
#include"imu.h"
#include "usart.h"
#include"remote_control.h"
extern uint8_t rx_data1[32];
remote_control RC(&huart3);
IMU imu;
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim) {
    if (htim->Instance == TIM6) {
        imu.acc_calculate();
        imu.gyro_calculate();
        imu.imu_yaww_roll_pitch();
    }
}

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart,uint16_t size) {
    if (huart->Instance==USART3) {
        RC.init();
        for (uint8_t i=0;i<size;i++) {
            RC.rx_buf[i]=rx_data1[i];
        }
        RC.handle(RC.rx_buf,size);
        HAL_UARTEx_ReceiveToIdle_DMA(&huart3,rx_data1,32);
    }
}
