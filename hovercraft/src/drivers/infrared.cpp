#include <math.h>

#include "infrared.h"
#include "adc.h"
#include "../config.h"

static float ema[8];
static uint8_t ema_ready = 0;  // bit n set once channel n has a value

// Curve fit for the GP2Y0A21. Readings under 80 (~99 cm) are clamped
static float adc_to_cm(float value){
    if (value < 80) value = 80;
    float volts = value * (4.6 / 1023.0);
    return 29.988 * pow(volts, -1.173);
}

// Median of IR_SAMPLES reads rejects single spikes. 0xFFFF on failure
static uint16_t read_median(uint8_t channel){
    uint16_t s[IR_SAMPLES];
    for (uint8_t i = 0; i < IR_SAMPLES; i++) {
        s[i] = adc_read(channel);
        if (s[i] == 0xFFFF) return 0xFFFF;
    }
    for (uint8_t i = 1; i < IR_SAMPLES; i++) {  // insertion sort
        uint16_t v = s[i];
        int8_t j = i - 1;
        while (j >= 0 && s[j] > v) { s[j + 1] = s[j]; j--; }
        s[j + 1] = v;
    }
    return s[IR_SAMPLES / 2];
}

float ir_read_cm(uint8_t channel){
    if (channel >= 8) return -1.0f;
    uint16_t value = read_median(channel);
    if (value == 0xFFFF) return -1.0f;

    // Moving average on the raw value, before the nonlinear conversion
    uint8_t bit = 1 << channel;
    if (ema_ready & bit) {
        ema[channel] += IR_EMA_ALPHA * (value - ema[channel]);
    } else {
        ema[channel] = value;
        ema_ready |= bit;
    }
    return adc_to_cm(ema[channel]);
}
