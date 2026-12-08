#define F_CPU 16000000UL

#include <avr/io.h>
#include <avr/interrupt.h>
#include <util/delay.h>

#include "src/util.h"
#include "src/global.h"

uint16_t adc_read(uint8_t pin){
    if(pin >= 8){
        return 0xFFFF;
    }

    #ifndef ADC_REF_AREF

    ADMUX = (1 << REFS0) | (pin & 0x07);
    #else
    ADMUX = pin & 0x07;
    #endif
    _delay_us(10);

    // Discard the first conversion after switching channels.
    DIGITAL_WRITE_HIGH(ADCSRA, ADSC);
    while(DIGITAL_READ(ADCSRA, ADSC));

    DIGITAL_WRITE_HIGH(ADCSRA, ADSC);
    int guard = 20000;
    do {
        if(--guard == 0){
            return 0xFFFF;
        }
    } while (DIGITAL_READ(ADCSRA, ADSC));

    uint16_t value = ADCL;
    value |= (ADCH << 8);
    return value;
}
