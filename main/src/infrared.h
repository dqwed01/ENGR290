#ifndef INFRARED_H
#define INFRARED_H

#include <stdint.h>

#include "global.h"

void adc_init();
// Returns filtered distance in cm, or -1 on failure.
float ifr_read(uint8_t pin);

#endif
