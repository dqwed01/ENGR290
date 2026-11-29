#ifndef INFRARED_H
#define INFRARED_H

#include <stdint.h>

#include "global.h"

void adc_init();
float ifr_read(uint8_t pin);

#ifdef IR_RAW_STREAM
// The last ifr_read(pin) before the moving average: the median of the
// back-to-back samples only, in cm. -1 if that read failed or none yet.
// For comparing against the filtered value while tuning IFR_EMA_ALPHA.
float ifr_last_raw_cm(uint8_t pin);
#endif

#endif