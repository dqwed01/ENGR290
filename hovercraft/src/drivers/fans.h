#ifndef FANS_H
#define FANS_H

#include <stdint.h>

// Lift and thrust fans on Timer0 phase-correct PWM, 122.5 Hz. Starts off.
void fans_init();

// Duty cycle in percent, 0-100.
void fans_set_lift(uint8_t percent);
void fans_set_thrust(uint8_t percent);

#endif
