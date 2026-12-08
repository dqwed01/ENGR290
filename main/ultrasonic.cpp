#define F_CPU 16000000UL

#include <avr/io.h>
#include <util/delay.h>

#include "src/pins.h"
#include "src/util.h"
#include "src/ultrasonic.h"
#include "src/timer.h"

void us_sensor_init(){
    DDRB |= (OUTPUT << US1_TRIG);
    DIGITAL_WRITE_LOW(PORTB, US1_TRIG);
    DDRB &= ~(1 << US1_ECHO);
}

// Time allowed from the trigger to the echo pin going HIGH. The sensor sends
// its 40 kHz burst first, which doesn't depend on distance
#define US_START_TIMEOUT_US 2000

// Width of the pulse on the pin, in µs.
// 0      -> the pulse never started (sensor not responding)
// 0xFFFF -> the pulse lasted longer than timeout_us (nothing within range)
static uint16_t read_pulse(volatile uint8_t* p_port, uint8_t pin, uint8_t value, uint16_t timeout_us){
    uint32_t start = timer_micros();
    while (DIGITAL_READ(*p_port, pin) != value) {
        if (timer_micros() - start >= US_START_TIMEOUT_US) return 0;
    }

    start = timer_micros();
    while (DIGITAL_READ(*p_port, pin) == value) {
        if (timer_micros() - start >= timeout_us) return 0xFFFF;
    }
    return (uint16_t)(timer_micros() - start);
}

float us_read(){
    // A pulse we timed out on earlier is still running (with no echo the
    // sensor holds ECHO HIGH for ~38 ms). A trigger now would be ignored and
    // we'd time the tail of the old pulse
    if (DIGITAL_READ(PINB, US1_ECHO)) return US_NO_READING;

    // 10 µs trigger pulse
    DIGITAL_WRITE_HIGH(PORTB, US1_TRIG);
    _delay_us(10);
    DIGITAL_WRITE_LOW(PORTB, US1_TRIG);

    uint16_t pulse_us = read_pulse(&PINB, US1_ECHO, HIGH, US_TIMEOUT_US);
    if (pulse_us == 0) return US_NO_READING;
    if (pulse_us == 0xFFFF) return US_OUT_OF_RANGE;
    return (pulse_us <= 116) ? 2 : pulse_us / 58.0;  // 2 cm minimum
}
