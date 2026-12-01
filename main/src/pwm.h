#ifndef PWM_H
#define PWM_H

#include <stdint.h>

#define FAN_PWM_TOP 255   // Timer0 Phase Correct mode with TOP = 255, prescaler 256: 16 MHz / 256 / (2*255) = 122.5 Hz

void pwm_init(void);
void pwm_set_duty(volatile uint8_t* OCRx, uint8_t top, uint8_t percent);

#endif
