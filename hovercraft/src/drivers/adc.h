#ifndef ADC_H
#define ADC_H

#include <stdint.h>

// ADC at 125 kHz, external AREF reference.
void adc_init();

// One 10-bit conversion on `channel`, or 0xFFFF on failure.
uint16_t adc_read(uint8_t channel);

#endif
