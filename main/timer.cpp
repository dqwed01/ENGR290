#define F_CPU 16000000UL

#include <avr/io.h>
#include <avr/interrupt.h>

#include "src/timer.h"
#include "src/servo.h"

static volatile uint32_t ms_ticks = 0;

ISR(TIMER2_COMPB_vect){
    OCR2B += TICKS_1MS_64_PRESCALE;
    ms_ticks++;
}

// Mask interrupts while reading the 32-bit timer.
uint32_t timer_millis(){
    uint8_t sreg = SREG;
    cli();
    uint32_t ms = ms_ticks;
    SREG = sreg;
    return ms;
}

uint32_t timer_micros(){
    uint8_t sreg = SREG;
    cli();
    uint32_t ms   = ms_ticks;
    uint8_t  t    = TCNT2;
    uint8_t  next = OCR2B;
    uint8_t  since = t - next + TICKS_1MS_64_PRESCALE;

    // Account for a compare match whose interrupt has not run yet.
    if ((TIFR2 & (1 << OCF2B)) && (uint8_t)(t - next) < 128) {
        ms++;
        since = t - next;
    }
    SREG = sreg;
    return ms * 1000UL + since * 4U;
}

void timer_init(){
    // Timer2: 4 us ticks and a 1 ms compare interrupt.
    TCCR2B = 0;

    TCCR2A = 0;

    OCR2B = TICKS_1MS_64_PRESCALE;

    TIMSK2 = (1 << OCIE2B);

    TIFR2 = ~0;

    TCCR2B = (1 << CS22);

    // Select servo PWM mode before writing ICR1 and OCR1A.
    TCCR1B = (1 << WGM13) | (1 << WGM12);
    TCCR1A = (1 << COM1A1) | (1 << WGM11);
    TCNT1 = 0;

    ICR1 = SERVO_PWM_TOP;

    OCR1A = SERVO_PWM_CENTER;

    TCCR1B = (1 << WGM13) | (1 << WGM12) | (1 << CS11);

    OCR1A = SERVO_PWM_CENTER;

    // Timer0: approximately 122 Hz phase-correct fan PWM.
    TCCR0B = 0;

    TCCR0A = (1 << COM0A1) | (1 << COM0B1) | (1 << WGM00);

    OCR0A = OCR0B = 0;

    TIMSK0 = 0;

    TCCR0B = (1 << CS02);
}
