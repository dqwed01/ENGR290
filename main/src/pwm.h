#ifndef PWM_H
#define PWM_H

#include <stdint.h>

// Timer0 phase correct, TOP = 255, prescaler 256: 16 MHz / 256 / 510 = 122.5 Hz
#define FAN_PWM_TOP 255

void pwm_init(void);

// Set a fan's duty cycle: OCR0A = lift, OCR0B = thrust.
void pwm_set_duty(volatile uint8_t* OCRx, uint8_t top, uint8_t percent);

#endif
