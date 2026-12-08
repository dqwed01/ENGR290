/**
 * @file main.c
 * @author minht
 * @date 2026-09-28
 * @brief Main function
 *
 * Build options are in src/global.h.
 *
 * COURSE_TEST: IMU calibration (~5.5 s, keep the craft still), then
 *   START_DELAY_MS with the fans off, then lift on and the FSM (fsm.h) runs:
 *   straight legs steered by the IR sensors and IMU yaw, and U-turns.
 *   Everything stops after RUN_TIME_MS.
 * Otherwise, sensor mode: fans off, the IMU is read every loop and the IR
 *   and ultrasonic sensors every DISTANCE_READ_MS, for the streams and the
 *   EEPROM log. (COURSE_TEST doesn't read the ultrasonic sensor yet: us = -1)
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
#include "src/ultrasonic.h"
#include "src/logger.h"
#include "src/steering.h"
#include "src/fsm.h"

// Checked here rather than in global.h so each warning prints once,
// not once per .cpp file that includes it
#if defined(DEBUG_VERBOSE) && (defined(IMU_STREAM) || defined(IR_STREAM) || defined(IR_RAW_STREAM) || defined(US_STREAM))
#warning "DEBUG_VERBOSE text lines will be mixed into the Serial Plotter streams"
#endif
#if defined(TRIM_TEST) && !defined(COURSE_TEST)
#error "TRIM_TEST needs COURSE_TEST (global.h)"
#endif
#if defined(COURSE_TEST) && defined(DEBUG_VERBOSE)
#warning "DEBUG_VERBOSE prints block: the course test's steering will react slowly"
#endif

// ---- Tunable behaviour -----------------------------------------------------
#ifdef COURSE_TEST
#define SERVO_UPDATE_MS       20UL     // steering period
#define START_DELAY_MS        1000UL   // after calibration, before the fans spin up
#define RUN_TIME_MS           60000UL  // fans off and servo centered after this
#define TRIM_TEST_THRUST_PERCENT FSM_MOVE_THRUST_PERCENT  // TRIM_TEST: same as the
                                      // straights, since the offset needed scales with thrust

enum RunPhase { WAITING, RUNNING, DONE };
#else
#define DISTANCE_READ_MS      100UL    // IR + ultrasonic refresh (US needs >= ~60 ms)
#endif

int main(){
    hovercraft_init();
    logger_init();  // EEPROM_LOG only: waits at the download prompt if the log isn't armed
    uart_report_init();

    LogSample sample = {0, 0, 0, 0, -1, -1, -1, 0};
    float roll = 0, pitch = 0, dt = 0;
    // uint8_t bar_detected = false;  // bar handling off: see docs/notes.md
    servo_set_angle(STEER_TRIM_DEG);

    #ifdef COURSE_TEST
    RunPhase phase = WAITING;
    uint32_t phase_start_ms = timer_millis();
    uint32_t last_servo_ms = 0;
    #else
    uint32_t last_distance_ms = timer_millis() - DISTANCE_READ_MS;
    logger_start(timer_millis());  // no fans in sensor mode: record from boot
    #endif

    while(1) {
        uint32_t now = timer_millis();

        // No waiting: returns false if the IMU has no new sample yet.
        // Called once per loop only: a second call would miss samples and
        // split the yaw integration
        imu_read(&sample.yaw_deg, &roll, &pitch, &sample.ax_g, &sample.ay_g, &sample.az_g, &dt);
        // Bar handling off: it blocked the loop for 2 s and ran in sensor
        // mode too. See docs/notes.md for the planned fix
        // sample.us_cm = us_read();
        // if(sample.us_cm <= US_BAR_HEIGHT && sample.us_cm != -1 && !bar_detected){
        //     bar_detected = true;
        //     pwm_set_duty(&OCR0A, 255, 0);
        //     pwm_set_duty(&OCR0B, 255, 0);
        //     _delay_ms(2000);
        //     pwm_set_duty(&OCR0A, 255, FSM_REGULAR_LIFT_PERCENT);
        //     pwm_set_duty(&OCR0B, 255, FSM_MOVE_THRUST_PERCENT);
        // }
        // else if(us_bar_reading_cm > US_BAR_HEIGHT && bar_detected){
        //     bar_detected = false;
        // }
        #ifdef COURSE_TEST
        switch (phase) {
        case WAITING:
            if ((uint32_t)(now - phase_start_ms) >= START_DELAY_MS) {
                #ifdef TRIM_TEST
                // No FSM: fixed fans, servo at trim (see global.h)
                pwm_set_duty(&OCR0A, 255, FSM_REGULAR_LIFT_PERCENT);
                pwm_set_duty(&OCR0B, 255, TRIM_TEST_THRUST_PERCENT);
                servo_set_angle(STEER_TRIM_DEG);
                #else
                fsm_init(sample.yaw_deg, now);  // thrust on, holds the starting heading
                #endif
                logger_start(now);  // EEPROM_LOG: an armed log records from here
                phase = RUNNING;
                phase_start_ms = now;
                last_servo_ms = now;
            }
            break;

        case RUNNING:
            // Move / Turn FSM: drives the servo and thrust fan
            if ((uint32_t)(now - last_servo_ms) >= SERVO_UPDATE_MS) {
                last_servo_ms = now;
                sample.ir1_cm = ifr_read(STEER_IR_LEFT_PIN);
                sample.ir2_cm = ifr_read(STEER_IR_RIGHT_PIN);
                #ifndef TRIM_TEST
                fsm_update(sample.ir1_cm, sample.ir2_cm, sample.yaw_deg, now);
                #endif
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
        #else
        // Sensor mode: fans stay off (pwm starts at 0 %)
        if ((uint32_t)(now - last_distance_ms) >= DISTANCE_READ_MS) {
            last_distance_ms += DISTANCE_READ_MS;
            sample.ir1_cm = ifr_read(IR_SENSOR1_PIN);
            sample.ir2_cm = ifr_read(IR_SENSOR2_PIN);
            sample.us_cm = us_read();
        }
        #endif

        sample.servo_deg = servo_get_angle();
        uart_report_update(now, &sample, roll, pitch);  // *_STREAM sections only, never blocks
        logger_update(now, &sample);  // EEPROM_LOG only, empty otherwise
    }

    return 0;
}
