#ifndef TIMER_H
#define TIMER_H

#include <stdint.h>

// Timer2 compare interrupt every 1 ms.
void timer_init();

// Time since timer_init(). Compare as (uint32_t)(now - then) so wraparound
// doesn't matter.
uint32_t timer_millis();
uint32_t timer_micros();  // 4 µs resolution

#endif
