#include <avr/io.h>
#include <avr/interrupt.h>

#include "timer.h"

#define TICKS_PER_MS 250  // 16 MHz / 64 = 250 kHz

static volatile uint32_t ms_ticks = 0;

ISR(TIMER2_COMPB_vect){
    OCR2B += TICKS_PER_MS;
    ms_ticks++;
}

void timer_init(){
    TCCR2B = 0;              // stopped
    TCCR2A = 0;              // normal mode
    OCR2B = TICKS_PER_MS;
    TIMSK2 = _BV(OCIE2B);
    TIFR2 = 0xFF;            // clear pending flags
    TCCR2B = _BV(CS22);      // prescaler 64: 4 µs per tick
}

uint32_t timer_millis(){
    uint8_t sreg = SREG;
    cli();                   // a 32-bit read isn't atomic on AVR
    uint32_t ms = ms_ticks;
    SREG = sreg;
    return ms;
}

uint32_t timer_micros(){
    uint8_t sreg = SREG;
    cli();
    uint32_t ms    = ms_ticks;
    uint8_t  t     = TCNT2;
    uint8_t  next  = OCR2B;
    uint8_t  since = t - next + TICKS_PER_MS;  // ticks since the last compare

    // The compare matched but the ISR hasn't run yet (interrupts are off)
    if ((TIFR2 & _BV(OCF2B)) && (uint8_t)(t - next) < 128) {
        ms++;
        since = t - next;
    }
    SREG = sreg;
    return ms * 1000UL + since * 4U;
}
