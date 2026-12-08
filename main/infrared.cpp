#include <avr/io.h>
#include <math.h>

#include "src/util.h"
#include "src/infrared.h"

// Two stages of smoothing on the raw ADC value, before the nonlinear cm
// conversion:
//  1. median of IFR_SAMPLES back-to-back reads rejects single spikes
//  2. an exponential moving average per pin (higher alpha = faster response)
#define IFR_SAMPLES    5      // odd; each read takes ~0.2 ms
#define IFR_EMA_ALPHA  0.3f

static float ifr_ema[8];
static uint8_t ifr_ema_ready = 0;  // bit n set once pin n has a first value

// GP2Y0A21 curve fit. Readings under 80 (~99 cm) are clamped
static float adc_to_cm(float value){
    if (value < 80) value = 80;
    float voltage = value * (4.6 / 1023.0);
    return 29.988 * pow(voltage, -1.173);
}

// 0xFFFF if any read fails
static uint16_t adc_read_median(uint8_t pin){
    uint16_t s[IFR_SAMPLES];
    for (uint8_t i = 0; i < IFR_SAMPLES; i++) {
        s[i] = adc_read(pin);
        if (s[i] == 0xFFFF) return 0xFFFF;
    }
    // Insertion sort
    for (uint8_t i = 1; i < IFR_SAMPLES; i++) {
        uint16_t v = s[i];
        int8_t j = i - 1;
        while (j >= 0 && s[j] > v) { s[j + 1] = s[j]; j--; }
        s[j + 1] = v;
    }
    return s[IFR_SAMPLES / 2];
}

void adc_init(){
    // Prescaler 128: 16 MHz / 128 = 125 kHz ADC clock
    ADCSRA = (1 << ADEN) | (1 << ADPS2) | (1 << ADPS1) | (1 << ADPS0);
    // Digital input buffers off on the IR pins (ADC0, ADC1)
    DIDR0 |= (1 << ADC0D) | (1 << ADC1D);
}

float ifr_read(uint8_t pin){
    if (pin >= 8) return -1.0;

    uint16_t value = adc_read_median(pin);
    if (value == 0xFFFF) return -1.0;

    uint8_t mask = 1 << pin;
    if (ifr_ema_ready & mask) {
        ifr_ema[pin] += IFR_EMA_ALPHA * (value - ifr_ema[pin]);
    } else {
        ifr_ema[pin] = value;  // seed with the first reading
        ifr_ema_ready |= mask;
    }
    return adc_to_cm(ifr_ema[pin]);
}
