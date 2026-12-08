#include <avr/io.h>
#include <avr/interrupt.h>

#include "src/timer.h"
#include "src/servo.h"

static volatile uint32_t ms_ticks = 0;

// Every 1 ms: 250 ticks x 4 µs at prescaler 64
ISR(TIMER2_COMPB_vect){
    OCR2B += TICKS_1MS_64_PRESCALE;
    ms_ticks++;
}

uint32_t timer_millis(){
    uint8_t sreg = SREG;
    cli();  // a 32-bit read is not atomic on AVR
    uint32_t ms = ms_ticks;
    SREG = sreg;
    return ms;
}

uint32_t timer_micros(){
    uint8_t sreg = SREG;
    cli();
    uint32_t ms    = ms_ticks;
    uint8_t  t     = TCNT2;
    uint8_t  next  = OCR2B;                               // next compare point
    uint8_t  since = t - next + TICKS_1MS_64_PRESCALE;    // ticks since the last compare, 0..249

    // The compare matched but the ISR hasn't run yet (interrupts are off).
    // (t - next) < 128 means TCNT2 is past the match, not just before it
    if ((TIFR2 & (1 << OCF2B)) && (uint8_t)(t - next) < 128) {
        ms++;
        since = t - next;
    }
    SREG = sreg;
    return ms * 1000UL + since * 4U;
}

void timer_init(){
    // ---- Timer2: 1 ms interrupt for timer_millis() ----
    TCCR2B = 0;                       // stopped
    TCCR2A = 0;                       // normal mode
    OCR2B = TICKS_1MS_64_PRESCALE;
    TIMSK2 = (1 << OCIE2B);           // interrupt on compare B
    TIFR2 = ~0;                       // clear pending flags
    TCCR2B = (1 << CS22);             // prescaler 64, start

    // ---- Timer1: servo PWM on PB1 (OC1A) ----
    // Select the mode with the clock stopped, before writing ICR1 and OCR1A:
    // ICR1 can only be written once the mode uses it as TOP, and OCR1A is
    // double buffered in PWM modes.
    // WGM13:10 = 1110: fast PWM, TOP = ICR1. COM1A1: non-inverting
    TCCR1B = (1 << WGM13) | (1 << WGM12);
    TCCR1A = (1 << COM1A1) | (1 << WGM11);
    TCNT1 = 0;
    ICR1 = SERVO_PWM_TOP;             // 20 ms period
    OCR1A = SERVO_PWM_CENTER;         // 1.5 ms pulse
    TCCR1B = (1 << WGM13) | (1 << WGM12) | (1 << CS11);  // prescaler 8 (0.5 µs/tick), start
    OCR1A = SERVO_PWM_CENTER;         // again, now that the timer runs in its final mode

    // ---- Timer0: fan PWM on PD6 (OC0A, lift) and PD5 (OC0B, thrust) ----
    // WGM02:00 = 001: phase correct, TOP = 0xFF. 16 MHz / 256 / 510 = 122.5 Hz.
    // At 31.4 kHz the fans showed little difference between 60 and 80 % duty.
    TCCR0B = 0;
    TCCR0A = (1 << COM0A1) | (1 << COM0B1) | (1 << WGM00);
    OCR0A = OCR0B = 0;                // fans off
    TIMSK0 = 0;
    TCCR0B = (1 << CS02);             // prescaler 256, start
}
