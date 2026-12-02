#define F_CPU 16000000UL

#include <avr/io.h>
#include <avr/interrupt.h>

#include "src/hovercraft.h"
#include "src/pins.h"
#include "src/util.h"
#include "src/ultrasonic.h"
#include "src/timer.h"
#include "src/infrared.h"
#include "src/pwm.h"
#include "src/servo.h"
#include "src/global.h"
#include "src/imu.h"

void hovercraft_init(){
    cli();
    UART_init();
    pwm_init();
    servo_init();
    timer_init();
    us_sensor_init();
    adc_init();
    imu_init();
    sei();
}