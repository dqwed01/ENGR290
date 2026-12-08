#ifndef F_CPU
#define F_CPU 16000000UL
#endif

#include <avr/io.h>
#include <util/delay.h>

#include "ultrasonic.h"
#include "timer.h"
#include "../config.h"
#include "../pins.h"

#define START_TIMEOUT_US  2000                 // trigger to echo start (fixed burst time)
#define ECHO_TIMEOUT_US   (US_MAX_CM * 58U)    // the echo pulse is ~58 µs per cm

static bool echo_high(){
    return PINB & _BV(US_ECHO_PIN);
}

void us_init(){
    DDRB |= _BV(US_TRIG_PIN);
    PORTB &= ~_BV(US_TRIG_PIN);
    DDRB &= ~_BV(US_ECHO_PIN);
}

float us_read_cm(){
    // A timed-out pulse can still be running (with no echo the sensor holds
    // ECHO high for ~38 ms). A new trigger would be ignored
    if (echo_high()) return US_NO_READING;

    PORTB |= _BV(US_TRIG_PIN);
    _delay_us(10);
    PORTB &= ~_BV(US_TRIG_PIN);

    uint32_t start = timer_micros();
    while (!echo_high()) {
        if (timer_micros() - start >= START_TIMEOUT_US) return US_NO_READING;
    }
    start = timer_micros();
    while (echo_high()) {
        if (timer_micros() - start >= ECHO_TIMEOUT_US) return US_OUT_OF_RANGE;
    }
    uint16_t pulse_us = (uint16_t)(timer_micros() - start);
    return (pulse_us <= 116) ? 2.0f : pulse_us / 58.0f;  // 2 cm minimum
}
