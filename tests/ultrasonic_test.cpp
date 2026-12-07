#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <math.h>

#include <avr/io.h>
#include "src/pins.h"
#include "src/ultrasonic.h"

volatile uint8_t DDRB = 0, PORTB = 0, PINB = 0, SREG = 0;
volatile uint8_t PCMSK0 = 0, PCIFR = 0, PCICR = 0;
static uint32_t fake_ms = 0, fake_us = 0;
static unsigned triggers = 0;

#define CHECK(condition) do { if (!(condition)) { \
    fprintf(stderr, "%s:%d: %s\n", __func__, __LINE__, #condition); \
    exit(1); \
} } while (0)

uint32_t timer_millis() { return fake_ms; }
uint32_t timer_micros() { return fake_us; }
void PCINT0_vect();

void fake_delay_us(double microseconds) {
    CHECK(microseconds == 10);
    CHECK(PORTB & (1 << US1_TRIG));
    CHECK(!(SREG & 0x80));
    triggers++;
    fake_us += static_cast<uint32_t>(microseconds);
}

static void reset(uint32_t milliseconds = 0, uint32_t microseconds = 0) {
    fake_ms = milliseconds;
    fake_us = microseconds;
    triggers = 0;
    DDRB = PORTB = PINB = PCMSK0 = PCIFR = PCICR = 0;
    SREG = 0x80;
    us_sensor_init();
}

static void update(uint32_t milliseconds, uint32_t microseconds) {
    fake_ms = milliseconds;
    fake_us = microseconds;
    us_update(milliseconds);
}

static void edge(bool high, uint32_t microseconds) {
    fake_us = microseconds;
    if (high) PINB |= (1 << US1_ECHO);
    else PINB &= ~(1 << US1_ECHO);
    uint8_t saved = SREG;
    SREG &= static_cast<uint8_t>(~0x80U);
    PCINT0_vect();
    SREG = saved;
}

static void expect_reading(float expected) {
    float distance = -123;
    uint8_t saved = SREG;
    CHECK(us_take_reading(&distance));
    CHECK(SREG == saved);
    CHECK(fabsf(distance - expected) < 0.01f);
    CHECK(!us_take_reading(&distance));
    CHECK(fabsf(distance - expected) < 0.01f);
}

static void expect_none() {
    float distance = -123;
    CHECK(!us_take_reading(&distance));
    CHECK(distance == -123);
}

static void test_initialization() {
    reset();
    DDRB = PORTB = PCMSK0 = PCICR = 0xFF;
    SREG = 0x25; // Initialization must preserve an already-disabled caller.
    us_sensor_init();
    CHECK(DDRB == static_cast<uint8_t>(0xFF & ~(1 << US1_ECHO)));
    CHECK(PORTB == static_cast<uint8_t>(0xFF & ~(1 << US1_ECHO) & ~(1 << US1_TRIG)));
    CHECK(PCMSK0 == 0xFF && PCICR == 0xFF);
    CHECK(PCIFR == (1 << PCIF0));
    CHECK(SREG == 0x25);
    expect_none();
}

static void test_valid_and_fresh_once() {
    reset();
    expect_none();
    us_update(fake_ms);
    CHECK(triggers == 1);
    CHECK(!(PORTB & (1 << US1_TRIG)));
    CHECK(SREG == 0x80);
    edge(true, 200);
    expect_none();
    edge(false, 780); // 580 us = 10 cm, independent of main-loop polling.
    SREG = 0x25;
    expect_reading(10);
    edge(false, 900); // An unrelated/late interrupt must not duplicate it.
    expect_none();
}

static void test_minimum_and_range() {
    reset();
    us_update(0);
    edge(true, 200);
    edge(false, 280);
    expect_reading(2);

    update(100, 100000);
    edge(true, 100200);
    edge(false, 100200 + US_TIMEOUT_US);
    expect_reading(US_MAX_CM);

    update(200, 200000);
    edge(true, 200200);
    edge(false, 200201 + US_TIMEOUT_US);
    expect_reading(US_OUT_OF_RANGE);
}

static void test_start_timeout_and_late_edge() {
    reset();
    us_update(0);
    update(1, US_START_TIMEOUT_US - 1);
    expect_none();
    update(2, US_START_TIMEOUT_US);
    expect_reading(US_NO_READING);
    edge(true, 2500);
    edge(false, 3080);
    expect_none();

    // A late rise is rejected in the ISR even before service sees timeout.
    update(100, 100000);
    edge(true, 100000 + US_START_TIMEOUT_US);
    expect_reading(US_NO_READING);
    edge(false, 103000);
    expect_none();
}

static void test_echo_timeout_and_recovery() {
    reset();
    us_update(0);
    edge(true, 200);
    update(3, 201 + US_TIMEOUT_US);
    expect_reading(US_OUT_OF_RANGE);
    edge(false, 38000); // Sensor's old pulse tail must be ignored.
    expect_none();
    update(100, 100000);
    edge(true, 100200);
    edge(false, 101360);
    expect_reading(20);
}

static void test_busy_echo_and_spacing() {
    reset();
    PINB |= (1 << US1_ECHO);
    us_update(0);
    CHECK(triggers == 0);
    expect_reading(US_NO_READING);
    update(99, 99000);
    expect_none();
    update(100, 100000);
    CHECK(triggers == 0);
    expect_reading(US_NO_READING);
    edge(false, 101000);
    update(101, 101000);
    CHECK(triggers == 0);
    update(200, 200000);
    CHECK(triggers == 1);
    edge(true, 200200);
    edge(false, 200780);
    expect_reading(10);
    update(299, 299000);
    CHECK(triggers == 1);
    update(300, 300000);
    CHECK(triggers == 2);
    update(302, 302000);
    expect_reading(US_NO_READING);
    update(1000, 1000000); // Missed periods produce one ping, no catch-up burst.
    CHECK(triggers == 3);
    update(1000, 1000010);
    CHECK(triggers == 3);
}

static void test_millisecond_wrap() {
    reset(UINT32_MAX - 47, 500000);
    us_update(fake_ms);
    CHECK(triggers == 1);
    edge(true, 500200);
    edge(false, 500780);
    expect_reading(10);
    update(51, 599000); // 99 ms since the previous trigger.
    CHECK(triggers == 1);
    update(52, 600000);
    CHECK(triggers == 2);
}

static void test_microsecond_wrap() {
    reset(0, UINT32_MAX - 255);
    us_update(0);
    edge(true, UINT32_MAX - 15);
    edge(false, 564); // 580 us after the rise, across micros wrap.
    expect_reading(10);

    reset(0, UINT32_MAX - 15);
    us_update(0);
    update(2, 1984); // 2000 us since the trigger, across wrap.
    expect_reading(US_NO_READING);
}

int main() {
    test_initialization();
    test_valid_and_fresh_once();
    test_minimum_and_range();
    test_start_timeout_and_late_edge();
    test_echo_timeout_and_recovery();
    test_busy_echo_and_spacing();
    test_millisecond_wrap();
    test_microsecond_wrap();
    puts("Ultrasonic tests passed (8 scenarios).");
}
