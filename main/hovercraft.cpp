#include <avr/io.h>
#include <avr/interrupt.h>

#include "src/hovercraft.h"
#include "src/ultrasonic.h"
#include "src/timer.h"
#include "src/infrared.h"
#include "src/pwm.h"
#include "src/servo.h"
#include "src/imu.h"

void hovercraft_init(){
    cli();
    pwm_init();
    servo_init();
    timer_init();
    us_sensor_init();
    adc_init();
    imu_init();
    sei();
}
