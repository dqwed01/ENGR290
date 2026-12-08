#include <avr/io.h>

#include "src/pins.h"
#include "src/util.h"
#include "src/pwm.h"
#include "src/global.h"

void pwm_init(void){
    DIGITAL_WRITE_HIGH(DDRD, LIFT_FAN_PWM);
    DIGITAL_WRITE_LOW(PORTD, LIFT_FAN_PWM);

    DIGITAL_WRITE_HIGH(DDRD, THRUST_FAN_PWM);
    DIGITAL_WRITE_LOW(PORTD, THRUST_FAN_PWM);
}

void pwm_set_duty(volatile uint8_t* OCRx, uint8_t top, uint8_t percent){
    if(percent > 100) percent = 100;

    *OCRx = (uint8_t)((top * percent) / 100);
}
