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
 * Configure the MPU6050 (+/-250 deg/s, +/-2 g, 100 Hz) and calibrate the gyro.
 * The board must be still. Takes ~4.5 s. Stops at the first failing step and
 * returns its status; with DEBUGGING_VERBOSE on, a failure is also printed over UART.
 * Needs UART_init() and timer_init() done first.
 */
MPU6050Status imu_init();

bool imu_read(float* p_yaw_deg, float* p_roll_deg, float* p_pitch_deg, 
                float* p_ax, float* p_ay, float* p_az, float* p_dt);

#endif
