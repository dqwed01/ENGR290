/**
 * @file main.c
 * @author minht
 * @date 2026-09-28
 * @brief Main function: go-straight test run
 *
 * Boot: IMU calibration (~5.5 s, keep the craft still), then START_DELAY_MS
 * with the fans off, then lift + thrust on and the steering holds the craft
 * straight using the IR sensors and IMU yaw (see steering.h). Everything
 * stops after RUN_TIME_MS.
 */
#include <avr/io.h>

#include "src/hovercraft.h"
#include "src/timer.h"
#include "src/pwm.h"
#include "src/pins.h"
#include "src/servo.h"
#include "src/global.h"
#include "src/imu.h"
#include "src/uart.h"
#include "src/infrared.h"
#include "src/logger.h"
#include "src/steering.h"

// ---- Tunable behaviour -----------------------------------------------------
#define SERVO_UPDATE_MS       20UL     // steering period
#define LIFT_DUTY_PERCENT     80
#define THRUST_DUTY_PERCENT   70
#define START_DELAY_MS        3000UL   // after calibration, before the fans spin up
#define RUN_TIME_MS           20000UL  // fans off and servo centered after this

enum RunPhase { WAITING, RUNNING, DONE };

int main(){
    hovercraft_init();
    #ifdef LOGGING
    logger_init();  // Waits at the download prompt if the log isn't armed
    #endif
    uart_report_init();

    LogSample sample = {0, 0, 0, 0, -1, -1, -1};
    float roll = 0, pitch = 0, dt = 0;

    RunPhase phase = WAITING;
    uint32_t phase_start_ms = timer_millis();
    uint32_t last_servo_ms = 0;
    servo_set_angle(STEER_TRIM_DEG);

    while(1) {
        uint32_t now = timer_millis();

        // No waiting: returns false if the IMU has no new sample yet.
        // Called once per loop only: a second call would miss samples and
        // split the yaw integration
        imu_read(&sample.yaw_deg, &roll, &pitch, &sample.ax_g, &sample.ay_g, &sample.az_g, &dt);

        switch (phase) {
        case WAITING:
            if ((uint32_t)(now - phase_start_ms) >= START_DELAY_MS) {
                steer_init(sample.yaw_deg);  // hold the heading it starts with
                pwm_set_duty(&OCR0A, 255, LIFT_DUTY_PERCENT);    // lift fan
                pwm_set_duty(&OCR0B, 255, THRUST_DUTY_PERCENT);  // thrust fan
                phase = RUNNING;
                phase_start_ms = now;
                last_servo_ms = now;
            }
            break;

        case RUNNING:
            // Go straight: IR balance + yaw damping on the thrust fan servo
            if ((uint32_t)(now - last_servo_ms) >= SERVO_UPDATE_MS) {
                last_servo_ms = now;
                sample.ir1_cm = ifr_read(STEER_IR_LEFT_PIN);
                sample.ir2_cm = ifr_read(STEER_IR_RIGHT_PIN);
                steer_update(sample.ir1_cm, sample.ir2_cm, sample.yaw_deg, now);
            }
            if ((uint32_t)(now - phase_start_ms) >= RUN_TIME_MS) {
                pwm_set_duty(&OCR0A, 255, 0);
                pwm_set_duty(&OCR0B, 255, 0);
                servo_set_angle(STEER_TRIM_DEG);
                phase = DONE;
            }
            break;

        case DONE:
            break;
        }

        #ifdef IMU_STREAM
        uart_report_update(now, sample.yaw_deg, roll, pitch, sample.ax_g, sample.ay_g, sample.az_g);
        #endif
        #ifdef LOGGING
        logger_update(now, &sample);
        #endif
    }

    return 0;
}
