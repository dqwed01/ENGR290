/**
 * @file main.ino
 * @brief ENGR 290 autonomous hovercraft: main loop
 *
 * Start-up: peripheral setup and gyro calibration (~4.5 s, keep the craft
 * still), then START_DELAY_MS with the fans off. The state machine (fsm.h)
 * then runs every CONTROL_PERIOD_MS until RUN_TIME_MS, when both fans stop.
 */
#include <avr/io.h>

#include "src/hovercraft.h"
#include "src/timer.h"
#include "src/pwm.h"
#include "src/servo.h"
#include "src/imu.h"
#include "src/infrared.h"
#include "src/ultrasonic.h"
#include "src/steering.h"
#include "src/fsm.h"

#define CONTROL_PERIOD_MS  20UL     // IR read, steering and FSM update
#define US_READ_MS         60UL     // ultrasonic: the sensor's ~60 ms cycle
#define START_DELAY_MS     1000UL   // after calibration, before the fans start
#define RUN_TIME_MS        60000UL  // everything stops after this

enum RunPhase { WAITING, RUNNING, DONE };

int main(){
    hovercraft_init();
    servo_set_angle(STEER_TRIM_DEG);

    float yaw_deg = 0;
    RunPhase phase = WAITING;
    uint32_t phase_start_ms = timer_millis();
    uint32_t last_control_ms = 0;
    uint32_t last_us_ms = 0;

    while (1) {
        uint32_t now = timer_millis();

        // Every loop, so no IMU sample is missed in the yaw integration
        imu_read(&yaw_deg);

        switch (phase) {
        case WAITING:
            if ((uint32_t)(now - phase_start_ms) >= START_DELAY_MS) {
                fsm_init(yaw_deg, now);  // fans on, holds the starting heading
                phase = RUNNING;
                phase_start_ms = now;
                last_control_ms = now;
            }
            break;

        case RUNNING:
            if ((uint32_t)(now - last_control_ms) >= CONTROL_PERIOD_MS) {
                last_control_ms = now;
                float ir_left_cm = ifr_read(STEER_IR_LEFT_PIN);
                float ir_right_cm = ifr_read(STEER_IR_RIGHT_PIN);
                // us_read() blocks for up to ~5.5 ms, so only read it every
                // US_READ_MS. The FSM gets US_NO_READING in between
                float us_cm = US_NO_READING;
                if ((uint32_t)(now - last_us_ms) >= US_READ_MS) {
                    last_us_ms = now;
                    us_cm = us_read();
                }
                fsm_update(ir_left_cm, ir_right_cm, us_cm, yaw_deg, now);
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
    }

    return 0;
}
