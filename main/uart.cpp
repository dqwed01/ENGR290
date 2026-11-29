#include <avr/io.h>
#include <stdio.h>
#include <stdlib.h>

#include "src/uart.h"
#include "src/timer.h"
#include "src/global.h"
#include "src/infrared.h"
#include "src/pins.h"

namespace {
char tx_buffer[128];  // every section on is ~120 bytes
uint8_t tx_length = 0;
uint8_t tx_position = 0;
uint32_t last_report_ms = 0;

void uart_tx_pump() {
    if (tx_position < tx_length && (UCSR0A & (1 << UDRE0))) {
        UDR0 = tx_buffer[tx_position++];
    }
}

#if defined(IMU_STREAM) || defined(IR_STREAM) || defined(IR_RAW_STREAM) || defined(US_STREAM)
// Appends " label:value" (no leading space for the first field). Stops
// adding once the buffer is full, leaving room for "\r\n".
void append_field(uint8_t* length, const char* label, float value, uint8_t decimals) {
    // Keep dtostrf() inside its buffer: a runaway yaw integral or a garbage
    // reading can't print more than 7 integer digits
    if (value > 9999999.0f)  value = 9999999.0f;
    if (value < -9999999.0f) value = -9999999.0f;
    char number[16];
    dtostrf(value, 1, decimals, number);
    int n = snprintf(tx_buffer + *length, sizeof(tx_buffer) - 2 - *length,
                     "%s%s:%s", *length ? " " : "", label, number);
    if (n > 0 && *length + n < static_cast<int>(sizeof(tx_buffer)) - 2) *length += n;
}

bool uart_queue_report(const LogSample* s, float roll, float pitch) {
    if (tx_position < tx_length) {
        return false;  // last line still going out
    }

    (void)s;  // unused when only IR_RAW_STREAM is on
    uint8_t length = 0;
    #ifdef IMU_STREAM
    append_field(&length, "yaw", s->yaw_deg, 2);
    append_field(&length, "roll", roll, 2);
    append_field(&length, "pitch", pitch, 2);
    append_field(&length, "ax", s->ax_g, 3);
    append_field(&length, "ay", s->ay_g, 3);
    append_field(&length, "az", s->az_g, 3);
    #else
    (void)roll; (void)pitch;
    #endif
    #ifdef IR_STREAM
    append_field(&length, "ir1", s->ir1_cm, 2);
    append_field(&length, "ir2", s->ir2_cm, 2);
    #endif
    #ifdef IR_RAW_STREAM
    append_field(&length, "ir1_raw", ifr_last_raw_cm(IR_SENSOR1_PIN), 2);
    append_field(&length, "ir2_raw", ifr_last_raw_cm(IR_SENSOR2_PIN), 2);
    #endif
    #ifdef US_STREAM
    append_field(&length, "us", s->us_cm, 2);
    #endif
    tx_buffer[length++] = '\r';
    tx_buffer[length++] = '\n';

    tx_length = length;
    tx_position = 0;
    return true;
}
#endif
}

void UART_init() {
    tx_length = 0;
    tx_position = 0;
    UCSR0A = 0;  // Normal speed, matching the divisor in UBRR_VAL.
    UBRR0H = static_cast<uint8_t>(UBRR_VAL >> 8);
    UBRR0L = static_cast<uint8_t>(UBRR_VAL);
    UCSR0B = (1 << RXEN0) | (1 << TXEN0);
    UCSR0C = (1 << UCSZ01) | (1 << UCSZ00);  // 8 data bits, no parity, 1 stop bit.
}

void UART_transmit_char(unsigned char data) {
    // Finish any queued report first so blocking prints (DEBUG_VERBOSE,
    // logger prompt) don't land in the middle of a stream line
    while (tx_position < tx_length) uart_tx_pump();
    while (!(UCSR0A & (1 << UDRE0))) {}
    UDR0 = data;
}

void UART_transmit(const char* message) {
    for (const char* current = message; *current != '\0'; ++current) {
        UART_transmit_char(*current);
    }
}

unsigned char UART_receive() {
    while (!(UCSR0A & (1 << RXC0))) {}
    return UDR0;
}

bool UART_try_receive(unsigned char* data) {
    if (!(UCSR0A & (1 << RXC0))) return false;
    *data = UDR0;
    return true;
}

void uart_report_init() {
    last_report_ms = timer_millis();
}

void uart_report_update(uint32_t now, const LogSample* sample, float roll, float pitch) {
    uart_tx_pump();
    #if defined(IMU_STREAM) || defined(IR_STREAM) || defined(IR_RAW_STREAM) || defined(US_STREAM)
    if (static_cast<uint32_t>(now - last_report_ms) >= UART_REPORT_PERIOD_MS &&
        uart_queue_report(sample, roll, pitch)) {
        // Fell behind (a blocking print, or a line longer than the period
        // takes to send): skip ahead instead of bursting
        last_report_ms = (static_cast<uint32_t>(now - last_report_ms) >= 2 * UART_REPORT_PERIOD_MS)
                             ? now : last_report_ms + UART_REPORT_PERIOD_MS;
    }
    #else
    (void)now; (void)sample; (void)roll; (void)pitch;
    #endif
}
