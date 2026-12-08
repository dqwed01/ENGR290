#ifndef INFRARED_H
#define INFRARED_H

#include <stdint.h>

// Distance (cm) from the GP2Y0A21 IR sensor on ADC `channel`, filtered, or
// -1 if the read failed. Call adc_init() first.
float ir_read_cm(uint8_t channel);

#endif
