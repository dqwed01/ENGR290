#ifndef TIMER_H
#define TIMER_H

#include <stdint.h>

#define TICKS_1MS_64_PRESCALE 250

void timer_init();

uint32_t timer_millis();
// Four-microsecond resolution; unsigned subtraction handles rollover.
uint32_t timer_micros();

#endif
