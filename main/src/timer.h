#ifndef TIMER_H
#define TIMER_H

#include <stdint.h>

#define TICKS_1MS_64_PRESCALE 250   // Timer2 ticks per ms: 16 MHz / 64 = 250 kHz

// Timer2 (1 ms tick), Timer1 (servo PWM) and Timer0 (fan PWM).
void timer_init();

// Time since timer_init(). Compare with (uint32_t)(now - then) so the
// wraparound doesn't matter.
uint32_t timer_millis();
uint32_t timer_micros();  // 4 µs resolution

#endif
