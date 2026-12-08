#ifndef UTIL_H
#define UTIL_H

#include <stdint.h>

#define OUTPUT 1
#define HIGH   1

// Register bit operations
#define DIGITAL_WRITE_HIGH(x,y) (x) |= (1U<<(y))
#define DIGITAL_WRITE_LOW(x,y)  (x) &= ~(1U<<(y))
#define DIGITAL_READ(x,y)       (((x) >> (y)) & 1U)

// One 10-bit conversion on ADC channel `pin`, or 0xFFFF on failure.
uint16_t adc_read(uint8_t pin);

#endif
