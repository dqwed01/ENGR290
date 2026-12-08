#ifndef IMU_H
#define IMU_H

#include <stdint.h>

/*
 * MPU6050 IMU on the project's 16 MHz ATmega328P Nano. The driver itself is
 * private to imu.cpp. It owns the AVR TWI peripheral, so call these from the
 * main loop, not an ISR. SDA = PC4/A4, SCL = PC5/A5. Use the course board's
 * IMU connector/pull-ups.
 */
enum MPU6050Status {
    MPU6050_OK = 0,
    MPU6050_TIMEOUT,          // A bus operation or fresh-data wait timed out.
    MPU6050_NACK,             // The sensor did not acknowledge an address/byte.
    MPU6050_BUS_ERROR,        // Unexpected AVR TWI hardware status.
    MPU6050_WRONG_ID,         // WHO_AM_I did not contain 0x68.
    MPU6050_BAD_ARGUMENT,
    MPU6050_NOT_INITIALIZED
};

/*
 * Configure the MPU6050 (+/-500 deg/s, +/-2 g, 100 Hz) and calibrate the gyro.
 * The board must be still. Takes ~4.5 s. Stops at the first failing step and
 * returns its status. Always prints one "imu_init: ..." line with the result.
 * Needs UART_init() and timer_init() done first.
 */
MPU6050Status imu_init();

/*
 * Where the IMU sits relative to the craft's center of mass, along the
 * forward (X) axis. Negative = behind. The gyro (and so yaw) doesn't care,
 * but while the craft rotates the accelerometer there picks up extra terms
 * that imu_read() removes, so ax/ay are the center of mass's acceleration:
 *   ax_imu = ax_cm - x * w^2      (centripetal, toward the center of mass)
 *   ay_imu = ay_cm + x * alpha    (tangential, from the change in yaw rate)
 * with w the yaw rate in rad/s and alpha its rate of change in rad/s^2.
 * Roll and pitch are computed from the corrected values. Rotation about X
 * and Y is ignored (small on a hovercraft).
 */
#define IMU_OFFSET_X_M  (-0.07f)

/*
 * Non-blocking: returns false (outputs unchanged) if no new sample yet.
 * Adds the gyro Z rotation since the last sample to *p_yaw_deg.
 * ax/ay/az in g, center-of-mass corrected (see IMU_OFFSET_X_M).
 */
bool imu_read(float* p_yaw_deg, float* p_roll_deg, float* p_pitch_deg,
                float* p_ax, float* p_ay, float* p_az, float* p_dt);

// Yaw rate (deg/s, same sign as yaw) from the gyro, bias corrected and
// smoothed over every sample with IMU_RATE_ALPHA. Cleaner than differencing
// yaw (the IMU's 100 Hz samples aren't synchronized with a 20 ms control
// tick, so a window holds 1-3 of them) and than the last raw sample (fan
// vibration made the turn controller's servo jitter ~30 deg).
float imu_yaw_rate_dps();

// Moving average on the yaw rate, per 100 Hz sample: 0.3 -> ~28 ms time
// constant. Lower = smoother but more lag. Servo still jitters: lower it
#define IMU_RATE_ALPHA  0.3f

// Largest and smallest sideways acceleration (ay, in g, at the center of
// mass) since the last call, then starts over. Catches a short jolt, like a
// wall hit, that falls between two 20 ms steering ticks. With no sample
// since the last call: max -10, min +10 (no jolt either way).
void imu_take_ay_peaks(float* p_max_g, float* p_min_g);

// Smallest forward acceleration (ax, in g, center of mass) since the last
// call, then starts over: the hardest backward jolt, like a sudden stop.
// +10 with no sample since the last call.
float imu_take_ax_min_g();

/*
 * Floor slope and forward acceleration, for the lift limiter in fsm.cpp.
 *
 * While the craft hovers, the accelerometer can't see the floor's slope: it
 * reads only the fan, drag and skirt forces, the same downhill as uphill.
 * It only sees the slope while the craft sits still. So imu_level_anchor()
 * takes the slope from the accelerometer while still, and imu_read() turns
 * it with the gyro from then on (yaw for the 180s, pitch and roll for
 * changes in the floor). Gyro bias makes it drift a little: call
 * imu_level_anchor() again whenever the craft is still.
 */
// Call only while the craft has been still for ~0.5 s (fans off, landed).
void imu_level_anchor();

// The center of mass's real forward acceleration, gravity removed, in g.
// + = speeding up toward the nose. Integrate it for a speed estimate.
float imu_forward_accel_g();

// How hard the floor's slope pulls the craft toward its nose, in g
// (~ slope in rad: 0.017 g = 1 deg). + = facing downhill.
float imu_forward_slope_g();

// Smoothing on the accelerometer for imu_level_anchor(), per 100 Hz sample:
// 0.05 -> ~0.2 s time constant
#define IMU_LEVEL_ALPHA  0.05f

#endif
 