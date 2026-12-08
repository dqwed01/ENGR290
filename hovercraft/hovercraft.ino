// ENGR 290 autonomous hovercraft (README.md).
//
// Bare-metal AVR on an Arduino Nano: no Arduino core functions are used.
// After set-up and gyro calibration (~7 s, craft still) the fans start and
// the state machine runs every CONTROL_PERIOD_MS until RUN_TIME_MS.

#include <avr/interrupt.h>

#include "src/config.h"
#include "src/pins.h"
#include "src/control/fsm.h"
#include "src/drivers/adc.h"
#include "src/drivers/fans.h"
#include "src/drivers/imu.h"
#include "src/drivers/infrared.h"
#include "src/drivers/servo.h"
#include "src/drivers/timer.h"
#include "src/drivers/ultrasonic.h"

int main(){
    cli();
    fans_init();
    servo_init();
    timer_init();
    us_init();
    adc_init();
    imu_init();
    sei();
    servo_set_angle(STEER_TRIM_DEG);

    float yaw_deg = 0;
    bool running = true;
    uint32_t start_ms = timer_millis();
    uint32_t last_control_ms = start_ms;
    uint32_t last_us_ms = 0;
    fsm_init(yaw_deg, start_ms);

    while (1) {
        uint32_t now = timer_millis();

        // Every pass, so no 100 Hz sample is missed in the yaw integration
        imu_read(&yaw_deg);

        if (!running) continue;

        if ((uint32_t)(now - last_control_ms) >= CONTROL_PERIOD_MS) {
            last_control_ms = now;
            float ir_left_cm = ir_read_cm(IR_LEFT_ADC);
            float ir_right_cm = ir_read_cm(IR_RIGHT_ADC);
            // The ultrasonic blocks for up to ~5.5 ms, so it's read less often
            float us_cm = US_NO_READING;
            if ((uint32_t)(now - last_us_ms) >= US_READ_MS) {
                last_us_ms = now;
                us_cm = us_read_cm();
            }
            fsm_update(ir_left_cm, ir_right_cm, us_cm, yaw_deg, now);
        }

        if ((uint32_t)(now - start_ms) >= RUN_TIME_MS) {
            fans_set_lift(0);
            fans_set_thrust(0);
            servo_set_angle(STEER_TRIM_DEG);
            running = false;
        }
    }
}
