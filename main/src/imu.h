#ifndef IMU_H
#define IMU_H

#include <stdint.h>

enum MPU6050Status {
    MPU6050_OK = 0,
    MPU6050_TIMEOUT,
    MPU6050_NACK,
    MPU6050_BUS_ERROR,
    MPU6050_WRONG_ID,
    MPU6050_BAD_ARGUMENT,
    MPU6050_NOT_INITIALIZED
};

// Keep the board still while the gyro calibrates.
MPU6050Status imu_init();

// Sensor offset from the centre of mass in metres; negative is behind.
#define IMU_OFFSET_X_M  (-0.07f)

// Fresh samples update yaw/tilt in degrees and acceleration in g.
bool imu_read(float* p_yaw_deg, float* p_roll_deg, float* p_pitch_deg,
                float* p_ax, float* p_ay, float* p_az, float* p_dt);

float imu_yaw_rate_dps();

#define IMU_RATE_ALPHA  0.3f

// Anchor gravity only while landed and stationary.
void imu_level_anchor();

float imu_forward_accel_g();

float imu_forward_slope_g();

#define IMU_LEVEL_ALPHA  0.05f

#endif
