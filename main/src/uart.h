#ifndef UART_H
#define UART_H

#include <stdint.h>

#define UART_BAUD_RATE 9600
#define UBRR_VAL ((F_CPU / (16UL * UART_BAUD_RATE)) - 1)

void UART_init();
void UART_transmit_char(unsigned char data);
void UART_transmit(const char* message);
unsigned char UART_receive();
// Non-blocking: returns false if no byte has arrived.
bool UART_try_receive(unsigned char* data);

/*
 * Live IMU stream (IMU_STREAM in global.h). Every UART_REPORT_PERIOD_MS it
 * queues one line in Arduino Serial Plotter format:
 *   yaw:12.34 roll:-1.23 pitch:0.45 ax:0.012 ay:-0.020 az:1.003
 * ~65 bytes, so 10 Hz uses about 2/3 of the 9600-baud link.
 * tools/stream_imu.py records it to a CSV.
 */
#define UART_REPORT_PERIOD_MS 100UL

// Start the report schedule after hovercraft initialization completes.
void uart_report_init();

// Call once per main-loop iteration. Sends at most one queued byte without
// waiting, so the loop must not block (no _delay_ms) or the stream stalls.
// Queues a fresh line every UART_REPORT_PERIOD_MS once the last one is out.
void uart_report_update(uint32_t now, float yaw, float roll, float pitch,
                        float ax, float ay, float az);

#endif
