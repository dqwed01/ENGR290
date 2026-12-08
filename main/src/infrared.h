#ifndef INFRARED_H
#define INFRARED_H

#include <stdint.h>

void adc_init();

// Filtered distance (cm) from the Sharp IR sensor on ADC pin `pin`, or -1 if
// the ADC read failed.
float ifr_read(uint8_t pin);

#endif
