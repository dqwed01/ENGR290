#ifndef UART_H
#define UART_H

#include <stdint.h>

#include "global.h"
#include "logger.h"  // LogSample: the latest value of every sensor

#define UART_BAUD_RATE 9600
#define UBRR_VAL ((F_CPU / (16UL * UART_BAUD_RATE)) - 1)

void UART_init();
void UART_transmit_char(unsigned char data);
void UART_transmit(const char* message);
unsigned char UART_receive();
// Non-blocking: returns false if no byte has arrived.
bool UART_try_receive(unsigned char* data);

/*
 * Live sensor stream. Every UART_REPORT_PERIOD_MS it queues one line in
 * Arduino Serial Plotter format, with a section per sensor enabled in
 * global.h:
 *   IMU_STREAM     yaw:12.34 roll:-1.23 pitch:0.45 ax:0.012 ay:-0.020 az:1.003
 *   IR_STREAM      ir1:31.20 ir2:29.85
 *   IR_RAW_STREAM  ir1_raw:30.10 ir2_raw:31.42   (before the moving average)
 *   US_STREAM      us:42.10
 * The sections share one line, so the plotter shows them on one time axis.
 * Size: IMU ~62 bytes, IR ~20, IR raw ~28, US ~9. The 9600-baud link carries
 * ~96 bytes per 100 ms; a line is only queued once the last one is out, so
 * with more than that on the rate drops below 10 Hz (all four: ~8 Hz)
 * instead of backing up.
 * Values are the latest readings (LogSample, and the IR driver for raw);
 * failed reads show as -1.
 * tools/stream_sensors.py records it to a CSV.
 */
#define UART_REPORT_PERIOD_MS 100UL

// Start the report schedule after hovercraft initialization completes.
void uart_report_init();

// Call once per main-loop iteration. Sends at most one queued byte without
// waiting, so the loop must not block (no _delay_ms) or the stream stalls.
// With no *_STREAM option on, it never queues anything.
void uart_report_update(uint32_t now, const LogSample* sample, float roll, float pitch);

#endif
