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

// Run timing and the one-shot bar stop.
#define SERVO_UPDATE_MS 20UL
#define START_DELAY_MS  3000UL
#define RUN_TIME_MS     60000UL
#define BAR_STOP_MS     2000UL

enum RunPhase { WAITING, RUNNING, DONE };

int main(void) {
    hovercraft_init();
    servo_set_angle(STEER_TRIM_DEG);

    float yaw = 0, roll = 0, pitch = 0, dt = 0;
    float ax = 0, ay = 0, az = 0;
    float ir_left = -1, ir_right = -1, us_cm = -1;
    RunPhase phase = WAITING;
    uint32_t phase_start_ms = timer_millis();
    uint32_t last_servo_ms = 0, bar_start_ms = 0;
    bool bar_detected = false, bar_stopping = false;

    while (1) {
        uint32_t now = timer_millis();
        us_update(now);
        bool us_fresh = us_take_reading(&us_cm);
        imu_read(&yaw, &roll, &pitch, &ax, &ay, &az, &dt);
        now = timer_millis();

        switch (phase) {
        case WAITING:
            if ((uint32_t)(now - phase_start_ms) >= START_DELAY_MS) {
                fsm_init(yaw, now);
                phase = RUNNING;
                phase_start_ms = last_servo_ms = now;
            }
            break;

        case RUNNING:
            // Stop the run before a pending bar recovery can restart the fans.
            if ((uint32_t)(now - phase_start_ms) >= RUN_TIME_MS) {
                pwm_set_duty(&OCR0A, 255, 0);
                pwm_set_duty(&OCR0B, 255, 0);
                servo_set_angle(STEER_TRIM_DEG);
                phase = DONE;
                break;
            }

            if (us_fresh && !bar_detected && us_cm >= 0 && us_cm <= US_BAR_HEIGHT) {
                bar_detected = bar_stopping = true;
                bar_start_ms = now;
                pwm_set_duty(&OCR0A, 255, 0);
                pwm_set_duty(&OCR0B, 255, 0);
            }

            // Keep sensing while the craft is stopped beneath the bar.
            if (bar_stopping && (uint32_t)(now - bar_start_ms) >= BAR_STOP_MS) {
                bar_stopping = false;
                pwm_set_duty(&OCR0A, 255, FSM_REGULAR_LIFT_PERCENT);
                pwm_set_duty(&OCR0B, 255, FSM_MOVE_THRUST_PERCENT);
            }

            if ((uint32_t)(now - last_servo_ms) >= SERVO_UPDATE_MS) {
                last_servo_ms = now;
                ir_left = ifr_read(STEER_IR_LEFT_PIN);
                ir_right = ifr_read(STEER_IR_RIGHT_PIN);
                if (!bar_stopping)
                    fsm_update(ir_left, ir_right, yaw, now);
            }
            break;

        case DONE:
            break;
        }
    }
    return 0;
}
