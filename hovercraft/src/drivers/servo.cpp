#include <avr/io.h>

#include "servo.h"
#include "../config.h"
#include "../pins.h"

// Prescaler 8: one tick = 0.5 µs
#define SERVO_TOP           39999   // 40000 ticks = 20 ms period
#define SERVO_CENTER        3000    // 1.5 ms pulse
#define SERVO_TICKS_PER_DEG 20.0f   // 10 µs per degree

void servo_init(){
    DDRB |= _BV(SERVO_PIN);
    PORTB &= ~_BV(SERVO_PIN);

    // Select the mode with the clock stopped, before writing ICR1 and OCR1A:
    // ICR1 is only writable once it's TOP, and OCR1A is double buffered.
    // WGM13:10 = 1110: fast PWM, TOP = ICR1. COM1A1: non-inverting on OC1A
    TCCR1B = _BV(WGM13) | _BV(WGM12);
    TCCR1A = _BV(COM1A1) | _BV(WGM11);
    TCNT1 = 0;
    ICR1 = SERVO_TOP;
    OCR1A = SERVO_CENTER;
    TCCR1B = _BV(WGM13) | _BV(WGM12) | _BV(CS11);  // start
    OCR1A = SERVO_CENTER;  // again, now in the final mode
}

void servo_set_angle(float angle_deg){
    if (angle_deg > SERVO_MAX_DEG)  angle_deg = SERVO_MAX_DEG;
    if (angle_deg < -SERVO_MAX_DEG) angle_deg = -SERVO_MAX_DEG;
    OCR1A = (uint16_t)(SERVO_CENTER + angle_deg * SERVO_TICKS_PER_DEG);
}
