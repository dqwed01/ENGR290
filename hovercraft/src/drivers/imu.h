#ifndef IMU_H
#define IMU_H

#include <stdint.h>

// MPU6050 over TWI, polled at 100 Hz from the main loop.
enum ImuStatus {
    IMU_OK = 0,
    IMU_TIMEOUT,          // bus operation or data wait timed out
    IMU_NACK,             // sensor did not acknowledge
    IMU_BUS_ERROR,        // unexpected TWI status
    IMU_WRONG_ID,         // WHO_AM_I was not 0x68
    IMU_BAD_ARGUMENT,
    IMU_NOT_INITIALIZED
};

// +/-500 deg/s, +/-2 g, 20 Hz low-pass, 100 Hz output, then gyro bias
// calibration. The craft must be still for ~7 s. Needs timer_init().
ImuStatus imu_init();

// Non-blocking: false if there's no new sample. Otherwise adds the rotation
// since the last sample to *yaw_deg (+ = CCW) and updates the values below.
bool imu_read(float* yaw_deg);

// Smoothed yaw rate (deg/s, + = CCW).
float imu_yaw_rate_dps();

// Peak sideways acceleration (g, center of mass) either way since the last
// call. With no new sample: max -10, min +10.
void imu_take_ay_peaks(float* max_g, float* min_g);

// Lowest forward acceleration (g, center of mass) since the last call: the
// hardest backward jolt. +10 with no new sample.
float imu_take_ax_min_g();

#endif
