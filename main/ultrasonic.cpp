#define F_CPU 16000000UL

#include <avr/io.h>
#include <avr/interrupt.h>
#include <util/delay.h>

#include "src/pins.h"
#include "src/timer.h"
#include "src/ultrasonic.h"

namespace {
enum EchoState : uint8_t { IDLE, WAIT_RISE, WAIT_FALL };

volatile EchoState echo_state = IDLE;
volatile uint32_t trigger_us = 0;
volatile uint32_t rise_us = 0;
volatile uint16_t result_us = 0;
volatile bool result_ready = false;
uint32_t last_trigger_ms = 0;

constexpr uint16_t NO_PULSE = 0;
constexpr uint16_t LONG_PULSE = 0xFFFF;

// Only called with interrupts disabled (including from the pin-change ISR).
void complete(uint16_t pulse_us) {
    result_us = pulse_us;
    result_ready = true;
    echo_state = IDLE;
}
}

// PB0 is also Timer1's input-capture pin, but Timer1's ICR1 is the servo's
// PWM TOP. Pin-change interrupts capture both echo edges without changing
// any timer configuration or waiting in the steering loop.
ISR(PCINT0_vect) {
    bool high = (PINB & (1 << US1_ECHO)) != 0;
    if (echo_state == WAIT_RISE && high) {
        uint32_t now_us = timer_micros();
        if ((uint32_t)(now_us - trigger_us) >= US_START_TIMEOUT_US) {
            complete(NO_PULSE);  // a late pulse must not become a new reading
        } else {
            rise_us = now_us;
            echo_state = WAIT_FALL;
        }
    } else if (echo_state == WAIT_FALL && !high) {
        uint32_t pulse_us = (uint32_t)(timer_micros() - rise_us);
        complete(pulse_us > US_TIMEOUT_US ? LONG_PULSE : (uint16_t)pulse_us);
    }
}

void us_sensor_init() {
    uint8_t sreg = SREG;
    cli();
    DDRB |= (1 << US1_TRIG);
    PORTB &= ~(1 << US1_TRIG);
    DDRB &= ~(1 << US1_ECHO);
    PORTB &= ~(1 << US1_ECHO);  // echo input, no internal pull-up

    echo_state = IDLE;
    result_ready = false;
    result_us = NO_PULSE;
    last_trigger_ms = timer_millis() - US_READ_INTERVAL_MS;

    PCMSK0 |= (1 << US1_ECHO);  // PB0 = PCINT0
    PCIFR = (1 << PCIF0);      // discard an edge from before initialization
    PCICR |= (1 << PCIE0);
    SREG = sreg;
}

void us_update(uint32_t now_ms) {
    uint8_t sreg = SREG;
    cli();
    uint32_t now_us = timer_micros();

    if (echo_state == WAIT_RISE &&
        (uint32_t)(now_us - trigger_us) >= US_START_TIMEOUT_US) {
        complete(NO_PULSE);
    } else if (echo_state == WAIT_FALL &&
               (uint32_t)(now_us - rise_us) > US_TIMEOUT_US) {
        complete(LONG_PULSE);
    }

    if (echo_state == IDLE &&
        (uint32_t)(now_ms - last_trigger_ms) >= US_READ_INTERVAL_MS) {
        last_trigger_ms = now_ms;  // skip missed periods; never burst triggers
        if (PINB & (1 << US1_ECHO)) {
            // A timed-out echo can remain high for ~38 ms. Do not trigger
            // into it or measure its tail as a nearby obstacle.
            complete(NO_PULSE);
        } else {
            trigger_us = now_us;
            echo_state = WAIT_RISE;
            PORTB |= (1 << US1_TRIG);
            // The only wait: 10 us for TRIG, not milliseconds for ECHO.
            // Keep arming + TRIG atomic so no edge can be assigned to an
            // earlier attempt while the pulse is being started.
            _delay_us(10);
            PORTB &= ~(1 << US1_TRIG);
        }
    }
    SREG = sreg;
}

bool us_take_reading(float* distance_cm) {
    uint8_t sreg = SREG;
    cli();
    bool ready = result_ready;
    uint16_t pulse_us = result_us;
    result_ready = false;
    SREG = sreg;

    if (!ready) return false;
    if (pulse_us == NO_PULSE) {
        *distance_cm = US_NO_READING;
    } else if (pulse_us == LONG_PULSE) {
        *distance_cm = US_OUT_OF_RANGE;
    } else {
        *distance_cm = pulse_us <= 116 ? 2.0f : pulse_us / 58.0f;
    }
    return true;
}
