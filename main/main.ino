/**
 * Ground-test build based on turning-logic. Control tuning remains in fsm.h
 * and steering.h. EEPROM log t=0 is fan power-up; log state includes the
 * existing one-shot, two-second bar stop. US echo capture and that stop are
 * asynchronous so IMU integration and logging continue throughout the run.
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

#if defined(DEBUG_VERBOSE) && (defined(IMU_STREAM) || defined(IR_STREAM) || defined(IR_RAW_STREAM) || defined(US_STREAM))
#warning "DEBUG_VERBOSE text lines will be mixed into the Serial Plotter streams"
#endif
#if defined(TRIM_TEST) && !defined(COURSE_TEST)
#error "TRIM_TEST needs COURSE_TEST (global.h)"
#endif
#if defined(COURSE_TEST) && defined(DEBUG_VERBOSE)
#warning "DEBUG_VERBOSE prints block: the course test's steering will react slowly"
#endif

#ifdef COURSE_TEST
#define SERVO_UPDATE_MS       20UL
#define START_DELAY_MS        3000UL
#define RUN_TIME_MS           60000UL
#define BAR_STOP_MS           2000UL
#define TRIM_TEST_THRUST_PERCENT FSM_MOVE_THRUST_PERCENT
static_assert(LOG_DURATION_MS >= RUN_TIME_MS, "Log must cover the complete course run");
static_assert(static_cast<int>(FSM_ADVANCE) == LOG_ADVANCE, "Keep logged state codes aligned");
enum RunPhase { WAITING, RUNNING, DONE };
#else
#define DISTANCE_READ_MS      100UL
#endif

int main() {
    hovercraft_init();
    logger_init();
    uart_report_init();

    LogSample sample = {};
    sample.ir1_cm = sample.ir2_cm = sample.us_cm = -1;
    sample.steer_mode = 3; // not applicable until the FSM starts
    float roll = 0, pitch = 0, dt = 0;
    uint32_t last_imu_ms = 0;
    bool have_imu = false;
    servo_set_angle(STEER_TRIM_DEG);

    #ifdef COURSE_TEST
    RunPhase phase = WAITING;
    uint32_t phase_start_ms = timer_millis(), last_servo_ms = 0, bar_start_ms = 0;
    bool bar_detected = false, bar_stopping = false;
    #ifndef TRIM_TEST
    FsmState current_state = FSM_MOVE;
    #endif
    #else
    uint32_t last_distance_ms = timer_millis() - DISTANCE_READ_MS;
    sample.state = LOG_SENSOR;
    logger_start(timer_millis());
    #endif

    while (1) {
        uint32_t now = timer_millis();
        us_update(now);
        bool us_fresh = us_take_reading(&sample.us_cm);
        if (imu_read(&sample.yaw_deg, &roll, &pitch, &sample.ax_g, &sample.ay_g,
                     &sample.az_g, &dt)) {
            last_imu_ms = timer_millis();
            have_imu = true;
        }
        now = timer_millis();
        sample.imu_fresh = have_imu && static_cast<uint32_t>(now - last_imu_ms) < 100UL;
        sample.yaw_rate_dps = imu_yaw_rate_dps();

        #ifdef COURSE_TEST
        switch (phase) {
        case WAITING:
            if (static_cast<uint32_t>(now - phase_start_ms) >= START_DELAY_MS) {
                #ifdef TRIM_TEST
                pwm_set_duty(&OCR0A, 255, FSM_REGULAR_LIFT_PERCENT);
                pwm_set_duty(&OCR0B, 255, TRIM_TEST_THRUST_PERCENT);
                servo_set_angle(STEER_TRIM_DEG);
                sample.state = LOG_TRIM;
                #else
                fsm_init(sample.yaw_deg, now);
                current_state = FSM_MOVE;
                sample.state = static_cast<uint8_t>(current_state);
                #endif
                logger_start(now);
                phase = RUNNING;
                phase_start_ms = last_servo_ms = now;
            }
            break;

        case RUNNING:
            // Check run end before bar recovery so a stop cannot restart fans.
            if (static_cast<uint32_t>(now - phase_start_ms) >= RUN_TIME_MS) {
                pwm_set_duty(&OCR0A, 255, 0);
                pwm_set_duty(&OCR0B, 255, 0);
                servo_set_angle(STEER_TRIM_DEG);
                phase = DONE;
                sample.state = LOG_DONE;
                logger_stop();
                break;
            }
            // Same threshold and one-shot two-second stop as turning-logic.
            // It is only allowed while running, never at the USB prompt or
            // after DONE. Reading sensors and pumping the logger keep going.
            if (us_fresh && !bar_detected && sample.us_cm >= 0 && sample.us_cm <= US_BAR_HEIGHT) {
                bar_detected = bar_stopping = true;
                bar_start_ms = now;
                pwm_set_duty(&OCR0A, 255, 0);
                pwm_set_duty(&OCR0B, 255, 0);
            }
            if (bar_stopping && static_cast<uint32_t>(now - bar_start_ms) >= BAR_STOP_MS) {
                bar_stopping = false;
                pwm_set_duty(&OCR0A, 255, FSM_REGULAR_LIFT_PERCENT);
                pwm_set_duty(&OCR0B, 255, FSM_MOVE_THRUST_PERCENT);
            }
            if (static_cast<uint32_t>(now - last_servo_ms) >= SERVO_UPDATE_MS) {
                last_servo_ms = now;
                sample.ir1_cm = ifr_read(STEER_IR_LEFT_PIN);
                sample.ir2_cm = ifr_read(STEER_IR_RIGHT_PIN);
                #ifndef TRIM_TEST
                if (!bar_stopping)
                    current_state = fsm_update(sample.ir1_cm, sample.ir2_cm, sample.yaw_deg, now);
                #endif
            }
            #ifdef TRIM_TEST
            sample.state = bar_stopping ? LOG_BAR : LOG_TRIM;
            #else
            sample.state = bar_stopping ? static_cast<uint8_t>(LOG_BAR) : static_cast<uint8_t>(current_state);
            #endif
            break;
        case DONE:
            break;
        }
        #ifndef TRIM_TEST
        sample.steer_mode = (phase == RUNNING && !bar_stopping && current_state == FSM_MOVE)
                              ? static_cast<uint8_t>(steer_mode()) : 3;
        #endif
        #else
        (void)us_fresh;
        if (static_cast<uint32_t>(now - last_distance_ms) >= DISTANCE_READ_MS) {
            last_distance_ms = now;
            sample.ir1_cm = ifr_read(IR_SENSOR1_PIN);
            sample.ir2_cm = ifr_read(IR_SENSOR2_PIN);
        }
        #endif

        sample.servo_deg = servo_get_angle();
        sample.lift_pwm = OCR0A;
        sample.thrust_pwm = OCR0B;
        uart_report_update(now, &sample, roll, pitch);
        logger_update(now, &sample);
    }
    return 0;
}
