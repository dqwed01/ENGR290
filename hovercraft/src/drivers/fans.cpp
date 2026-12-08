#include <avr/io.h>

#include "fans.h"
#include "../pins.h"

static uint8_t duty(uint8_t percent){
    if (percent > 100) percent = 100;
    return (uint8_t)((255 * percent) / 100);
}

void fans_init(){
    DDRD |= _BV(LIFT_FAN_PIN) | _BV(THRUST_FAN_PIN);
    PORTD &= ~(_BV(LIFT_FAN_PIN) | _BV(THRUST_FAN_PIN));

    // Phase-correct PWM, TOP = 0xFF, prescaler 256: 16 MHz / 256 / 510 = 122.5 Hz.
    // At 31.4 kHz the fans barely responded between 60 and 80 % duty.
    TCCR0B = 0;
    TCCR0A = _BV(COM0A1) | _BV(COM0B1) | _BV(WGM00);
    OCR0A = OCR0B = 0;
    TIMSK0 = 0;
    TCCR0B = _BV(CS02);
}

void fans_set_lift(uint8_t percent){
    OCR0A = duty(percent);
}

void fans_set_thrust(uint8_t percent){
    OCR0B = duty(percent);
}
