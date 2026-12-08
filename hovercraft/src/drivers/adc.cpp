#ifndef F_CPU
#define F_CPU 16000000UL
#endif

#include <avr/io.h>
#include <util/delay.h>

#include "adc.h"
#include "../pins.h"

void adc_init(){
    ADCSRA = _BV(ADEN) | _BV(ADPS2) | _BV(ADPS1) | _BV(ADPS0);  // 16 MHz / 128
    DIDR0 |= _BV(IR_LEFT_ADC) | _BV(IR_RIGHT_ADC);              // digital inputs off
}

uint16_t adc_read(uint8_t channel){
    if (channel >= 8) return 0xFFFF;
    ADMUX = channel;  // REFS1:0 = 00: external AREF
    _delay_us(10);

    // Throw away one conversion to clear the previous channel's charge
    ADCSRA |= _BV(ADSC);
    while (ADCSRA & _BV(ADSC));

    ADCSRA |= _BV(ADSC);
    for (uint16_t guard = 20000; ADCSRA & _BV(ADSC); ) {
        if (--guard == 0) return 0xFFFF;
    }
    return ADC;
}
