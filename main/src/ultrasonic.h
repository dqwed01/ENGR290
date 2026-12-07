#ifndef ULTRASONIC_H
#define ULTRASONIC_H

#include <stdint.h>

// Distances beyond this are reported as US_OUT_OF_RANGE. The unsigned
// multiplier matters on AVR, where int is 16-bit. Must be <= 1129 cm.
#define US_MAX_CM            60
#define US_BAR_HEIGHT        35     // preserve the current turning-logic setting
#define US_TIMEOUT_US        (US_MAX_CM * 58U)
#define US_START_TIMEOUT_US  2000UL
#define US_READ_INTERVAL_MS  100UL  // >= 60 ms between ultrasonic bursts

#define US_NO_READING   (-1.0f)             // echo busy or sensor not responding
#define US_OUT_OF_RANGE ((float)US_MAX_CM + 1.0f)

// TRIG PB4 (D12), ECHO PB0 (D8). Uses PCINT0 and timer_micros(); does not
// reconfigure the timers used by the fans and servo. Call after timer_init().
void us_sensor_init();

// Call every loop with the current timer_millis(). Starts at most one ping
// every US_READ_INTERVAL_MS and services timeouts without waiting for ECHO.
// Only the 10 us TRIG pulse blocks. Echo edges are timestamped in the ISR.
void us_update(uint32_t now_ms);

// True once per completed attempt, including failures; writes centimetres
// or one of the sentinels above. False leaves *distance_cm unchanged.
// Call every loop after us_update(): only the latest completed result is
// retained if the caller stops consuming samples. Requires a non-null pointer.
bool us_take_reading(float* distance_cm);

#endif
