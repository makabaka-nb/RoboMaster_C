//
// Created by ROG STRIX on 2025/10/12.
//
#include"imu.h"

#include <cmath>


#include "bmi88.h"
#include"main.h"
#define g 9.81f
extern uint8_t rx_acc_data[6];
extern uint8_t rx_gyro_data[6];
extern float acc_data[3];
extern float gyro_data[3];
void IMU::acc_calculate() {
    uint8_t rx_acc_range_raw;
    bmi088_accel_read_reg(0x41,&rx_acc_range_raw,1);
    float rx_acc_range=(float) pow(2,rx_acc_range_raw+1)*1.5*g;
    bmi088_accel_read_reg(0x12,rx_acc_data,6);
    acc_[0]=(float)(int16_t)(rx_acc_data[0]|rx_acc_data[1]<<8)/32768.f*(float)rx_acc_range;
    acc_[1]=(float)(int16_t)(rx_acc_data[2]|rx_acc_data[3]<<8)/32768.f*(float)rx_acc_range;
    acc_[2]=(float)(int16_t)(rx_acc_data[4]|rx_acc_data[5]<<8)/32768.f*(float)rx_acc_range;
    acc_data[0]=acc_[0];acc_data[1]=acc_[1];acc_data[2]=acc_[2];
}
void IMU::gyro_calculate() {
    uint8_t rx_gyro_range_raw;
    bmi088_gyro_read_reg(0x0F,&rx_gyro_range_raw,1);
    float rx_gyro_range;
    switch(rx_gyro_range_raw) {
        case 0x00: rx_gyro_range=16.384f;
        case 0x01: rx_gyro_range=32.768f;
        case 0x02: rx_gyro_range=65.536f;
        case 0x03: rx_gyro_range=131.072f;
        case 0x04: rx_gyro_range=262.144f;
    }
    bmi088_gyro_read_reg(0x02,rx_gyro_data,6);

    gyro_[0]=(float)(int16_t)(rx_gyro_data[0]|rx_gyro_data[1]<<8)/(float)rx_gyro_range;
    gyro_[1]=(float)(int16_t)(rx_gyro_data[2]|rx_gyro_data[3]<<8)/(float)rx_gyro_range;
    gyro_[2]=(float)(int16_t)(rx_gyro_data[4]|rx_gyro_data[5]<<8)/(float)rx_gyro_range;
    gyro_data[0]=gyro_[0];gyro_data[1]=gyro_[1];gyro_data[2]=gyro_[2];
}

