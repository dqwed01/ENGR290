#include <avr/io.h>
#include <stdio.h>
#include <stdlib.h>

#include "src/uart.h"
#include "src/timer.h"

namespace {
char tx_buffer[96];
uint8_t tx_length = 0;
uint8_t tx_position = 0;
uint32_t last_report_ms = 0;

// A signed 32-bit float needs up to 39 integer digits, a decimal point,
// two fractional digits, and a terminator when formatted with dtostrf().
constexpr size_t FLOAT_TEXT_CAPACITY = 44;

void uart_tx_pump() {
    if (tx_position < tx_length && (UCSR0A & (1 << UDRE0))) {
        UDR0 = tx_buffer[tx_position++];
    }
}

bool uart_queue_report(float yaw, float roll, float pitch,
                       float ax, float ay, float az) {
    if (tx_position < tx_length) {
        return false;
    }

    char roll_text[FLOAT_TEXT_CAPACITY], pitch_text[FLOAT_TEXT_CAPACITY];
    char yaw_text[FLOAT_TEXT_CAPACITY], ax_text[FLOAT_TEXT_CAPACITY];
    char ay_text[FLOAT_TEXT_CAPACITY], az_text[FLOAT_TEXT_CAPACITY];
    dtostrf(yaw, 1, 2, yaw_text);
    dtostrf(roll, 1, 2, roll_text);
    dtostrf(pitch, 1, 2, pitch_text);
    dtostrf(ax, 1, 3, ax_text);
    dtostrf(ay, 1, 3, ay_text);
    dtostrf(az, 1, 3, az_text);

    // Serial Plotter "label:value" format; tools/stream_imu.py parses it too
    int length = snprintf(tx_buffer, sizeof(tx_buffer),
                          "yaw:%s roll:%s pitch:%s ax:%s ay:%s az:%s\r\n",
                          yaw_text, roll_text, pitch_text, ax_text, ay_text, az_text);
    if (length < 0) {
        return false;
    }
    if (length >= static_cast<int>(sizeof(tx_buffer))) {
        length = sizeof(tx_buffer) - 1;
    }
    tx_length = static_cast<uint8_t>(length);
    tx_position = 0;
    return true;
}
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
    // Finish any queued report first so blocking prints (debug plots, logger)
    // don't land in the middle of a stream line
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

void uart_report_update(uint32_t now, float yaw, float roll, float pitch,
                        float ax, float ay, float az) {
    uart_tx_pump();
    if (static_cast<uint32_t>(now - last_report_ms) >= UART_REPORT_PERIOD_MS &&
        uart_queue_report(yaw, roll, pitch, ax, ay, az)) {
        // Fell behind (e.g. a blocking print): skip ahead instead of bursting
        last_report_ms = (static_cast<uint32_t>(now - last_report_ms) >= 2 * UART_REPORT_PERIOD_MS)
                             ? now : last_report_ms + UART_REPORT_PERIOD_MS;
    }
}
