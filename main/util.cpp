#define F_CPU 16000000UL

#include <avr/io.h>
#include <util/delay.h>

#include "src/util.h"

uint16_t adc_read(uint8_t pin){
    if (pin >= 8) return 0xFFFF;

    ADMUX = pin & 0x07;  // external AREF reference
    _delay_us(10);

    // Throw away one conversion to clear the previous channel's charge
    DIGITAL_WRITE_HIGH(ADCSRA, ADSC);
    while (DIGITAL_READ(ADCSRA, ADSC));

    DIGITAL_WRITE_HIGH(ADCSRA, ADSC);
    int guard = 20000;
    do {
        if (--guard == 0) return 0xFFFF;
    } while (DIGITAL_READ(ADCSRA, ADSC));

    uint16_t value = ADCL;
    value |= (ADCH << 8);
    return value;
}
