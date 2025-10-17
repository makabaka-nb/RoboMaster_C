//
// Created by ROG STRIX on 2025/10/12.
//
#include"imu.h"

#include <cmath>


#include "bmi88.h"
#include"main.h"
#define g 9.81f
#define PI 3.14159265
extern uint8_t rx_acc_data[6];
extern uint8_t rx_gyro_data[6];
extern float acc_data[3];
extern float gyro_data[3];
extern float yaw,pitch,roll;
float gyro_data_normal[3];
float roll_acc,yaw_acc,pitch_acc,roll_gyro,yaw_gyro,pitch_gyro;
float dr_dt,dp_dt,dy_dt;

extern float yaw_test,pitch_test,roll_test;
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
        case 0x00: rx_gyro_range=16.384f;break;
        case 0x01: rx_gyro_range=32.768f;break;
        case 0x02: rx_gyro_range=65.536f;break;
        case 0x03: rx_gyro_range=131.072f;break;
        case 0x04: rx_gyro_range=262.144f;break;
    }
    bmi088_gyro_read_reg(0x02,rx_gyro_data,6);

    gyro_[0]=(float)(int16_t)(rx_gyro_data[0]|rx_gyro_data[1]<<8)/(float)rx_gyro_range;
    gyro_[1]=(float)(int16_t)(rx_gyro_data[2]|rx_gyro_data[3]<<8)/(float)rx_gyro_range;
    gyro_[2]=(float)(int16_t)(rx_gyro_data[4]|rx_gyro_data[5]<<8)/(float)rx_gyro_range;
    gyro_data[0]=gyro_[0];gyro_data[1]=gyro_[1];gyro_data[2]=gyro_[2];
    gyro_data_normal[0] = gyro_[0] * PI / 180.0f;
    gyro_data_normal[1] = gyro_[1] * PI / 180.0f;
    gyro_data_normal[2] = gyro_[2] * PI / 180.0f;
}

void IMU::imu_yaww_roll_pitch() {
    if (fabs(acc_data[0]) < 0.001f && fabs(acc_data[1]) < 0.001f) {
        return;
    }
    roll_acc=atan2(acc_data[1],acc_data[2]);
    pitch_acc=-atan2(acc_data[0],sqrt(acc_data[1]*acc_data[1]+acc_data[2]*acc_data[2]));
    yaw_acc=0.0f;
    dr_dt = gyro_data_normal[0] + gyro_data_normal[1] * sin(pitch) * sin(roll) / cos(pitch) + gyro_data_normal[2] *
            cos(roll) * sin(pitch) / cos(pitch);
    dp_dt=gyro_data_normal[1]*cos(roll)-gyro_data_normal[2]*sin(roll);
    dy_dt=gyro_data_normal[1]*sin(roll)/cos(pitch)+gyro_data_normal[2]*cos(roll)/cos(pitch);
    roll_gyro=roll+dr_dt*0.001;
    pitch_gyro=pitch+dp_dt*0.001;
    yaw_gyro=yaw+dy_dt*0.001;
    roll=roll_gyro+(roll_acc-roll_gyro)*0.02;
    pitch=pitch_gyro+(pitch_acc-pitch_gyro)*0.02;
    yaw=yaw_gyro;
    yaw_test=yaw/PI*180.0f;
    pitch_test=pitch/PI*180.0f;
    roll_test=roll/PI*180.0f;
}