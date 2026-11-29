/**
 * @file main.c
 * @author minht
 * @date 2026-09-28
 * @brief Main function
 */
#include <avr/io.h>
#include <math.h>

#include "src/hovercraft.h"
#include "src/util.h"
#include "src/timer.h"
#include "src/pwm.h"
#include "src/pins.h"
#include "src/servo.h"
#include "src/global.h"
#include "src/imu.h"
#include "src/uart.h"
#include "src/ultrasonic.h"
#include "src/infrared.h"
#include "src/logger.h"
#include <util/delay.h>

// ---- Tunable behaviour -----------------------------------------------------
#define PWM_ACCEL_OFF_G       0.11f   // |ax| below this  -> 0 %   duty
#define PWM_ACCEL_FULL_G      1.11f   // |ax| above this  -> 100 % duty
#define SERVO_UPDATE_MS       20UL    // servo angle refresh period
#define DISTANCE_READ_MS      100UL   // IR + ultrasonic refresh (US needs >= ~60 ms)
#define LIFT_DUTY_PERCENT     0
#define THRUST_DUTY_PERCENT   0       // Sensor test run: pushed by hand

int main(){
    hovercraft_init();
    logger_init();  // Waits at the download prompt if the log isn't armed
    uart_report_init();

    LogSample sample = {0, 0, 0, 0, -1, -1, -1};
    float roll = 0, pitch = 0, dt = 0;

    uint32_t last_distance_ms = timer_millis() - DISTANCE_READ_MS;

    pwm_set_duty(&OCR0A, 255, LIFT_DUTY_PERCENT);    // set lift fan
    pwm_set_duty(&OCR0B, 255, THRUST_DUTY_PERCENT);  // set thrust fan

    while(1) {
        // uint32_t now = timer_millis();

        // // No waiting: returns false if the IMU has no new sample yet
        // imu_read(&sample.yaw_deg, &roll, &pitch, &sample.ax_g, &sample.ay_g, &sample.az_g, &dt);

        // if ((uint32_t)(now - last_distance_ms) >= DISTANCE_READ_MS) {
        //     last_distance_ms += DISTANCE_READ_MS;
        //     sample.ir1_cm = ifr_read(IR_SENSOR1_PIN);
        //     sample.ir2_cm = ifr_read(IR_SENSOR2_PIN);
        //     sample.us_cm = us_read();
        // }

        // logger_update(now, &sample);

        // if (timer_millis() >= 60000) {
        //     pwm_set_duty(&OCR0A, 255, 0);  // zero lift fan
        //     pwm_set_duty(&OCR0B, 255, 0);  // zero thrust fan
        // }

        // ifr_read(IR_SENSOR1_PIN);
        // ifr_read(IR_SENSOR2_PIN);
        // // us_read();
    }

    return 0;
}
