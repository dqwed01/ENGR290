#ifndef UTIL_H
#define UTIL_H

#include <stdint.h>

#define INPUT 0
#define OUTPUT 1
#define HIGH 1
#define LOW 0

#define DIGITAL_WRITE_HIGH(x,y) (x) |= (1U<<(y))
#define DIGITAL_WRITE_LOW(x,y) (x) &= ~(1U<<(y))
#define DIGITAL_TOGGLE(x,y) (x) ^= (1U<<(y))
#define DIGITAL_READ(x,y) (((x) >> (y)) & 1U)

// Returns 0xFFFF if the channel or conversion is invalid.
uint16_t adc_read(uint8_t);
#endif
