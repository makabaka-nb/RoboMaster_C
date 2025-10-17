//
// Created by ROG STRIX on 2025/10/12.
//

#ifndef BMI088_IMU_H
#define BMI088_IMU_H
#ifdef __cplusplus
extern "C" {
#endif
#include <stdint.h>

class IMU {
private:
    uint8_t raw_range;
    float acc_[3];
    float gyro_[3];

public:
    IMU() {
        raw_range = 0;
        acc_[0] = 0;acc_[1] = 0;acc_[2] = 0;
        gyro_[0] = 0;gyro_[1] =0; gyro_[2] = 0;
    };
    void acc_calculate();
    void gyro_calculate();
    void imu_yaww_roll_pitch();
};
#ifdef __cplusplus
}
#endif
#endif //BMI088_IMU_H
