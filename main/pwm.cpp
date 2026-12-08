#include <avr/io.h>

#include "src/pins.h"
#include "src/util.h"
#include "src/pwm.h"

void pwm_init(void){
    DIGITAL_WRITE_HIGH(DDRD, LIFT_FAN_PWM);    // PD6 (OC0A) output
    DIGITAL_WRITE_LOW(PORTD, LIFT_FAN_PWM);

    DIGITAL_WRITE_HIGH(DDRD, THRUST_FAN_PWM);  // PD5 (OC0B) output
    DIGITAL_WRITE_LOW(PORTD, THRUST_FAN_PWM);
}

void pwm_set_duty(volatile uint8_t* OCRx, uint8_t top, uint8_t percent){
    if (percent > 100) percent = 100;
    // Phase correct mode handles OCR = 0 and OCR = 255 cleanly
    *OCRx = (uint8_t)((top * percent) / 100);
}
