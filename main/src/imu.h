#ifndef IMU_H
#define IMU_H

#include <stdint.h>

/*
 * MPU6050 IMU over TWI (SDA = PC4/A4, SCL = PC5/A5). Polled from the main
 * loop; no interrupts.
 */
enum MPU6050Status {
    MPU6050_OK = 0,
    MPU6050_TIMEOUT,          // bus operation or data wait timed out
    MPU6050_NACK,             // sensor did not acknowledge
    MPU6050_BUS_ERROR,        // unexpected TWI status
    MPU6050_WRONG_ID,         // WHO_AM_I was not 0x68
    MPU6050_BAD_ARGUMENT,
    MPU6050_NOT_INITIALIZED
};

// Configure the MPU6050 (+/-500 deg/s, +/-2 g, 100 Hz) and calibrate the
// gyro bias. The craft must be still. Takes ~4.5 s. Needs timer_init() first.
MPU6050Status imu_init();

// IMU position along the forward (X) axis relative to the center of mass,
// in m (negative = behind). While the craft rotates, the accelerometer there
// also reads centripetal and tangential terms; imu_read() removes them:
//   ax_imu = ax_cm - x * w^2
//   ay_imu = ay_cm + x * alpha
#define IMU_OFFSET_X_M  (-0.07f)

// Smoothing on the yaw rate per 100 Hz sample: 0.3 -> ~28 ms time constant.
#define IMU_RATE_ALPHA  0.3f

// Non-blocking: returns false if there's no new sample yet. Otherwise adds
// the gyro Z rotation since the last sample to *p_yaw_deg (+ = CCW) and
// updates the yaw rate and acceleration peaks below.
bool imu_read(float* p_yaw_deg);

// Smoothed yaw rate (deg/s, same sign as yaw).
float imu_yaw_rate_dps();

// Largest and smallest sideways acceleration (g, center of mass) since the
// last call, then starts over. Catches a short jolt, like a wall hit, between
// two control ticks. With no sample since the last call: max -10, min +10.
void imu_take_ay_peaks(float* p_max_g, float* p_min_g);

// Smallest forward acceleration (g, center of mass) since the last call, then
// starts over: the hardest backward jolt. +10 with no sample since the last call.
float imu_take_ax_min_g();

#endif
