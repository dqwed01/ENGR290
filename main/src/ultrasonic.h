#ifndef ULTRASONIC_H
#define ULTRASONIC_H

#include <stdint.h>

// Distances are in cm; -1 means no reading and 61 means beyond range.
#define US_MAX_CM            60
#define US_BAR_HEIGHT        35
#define US_TIMEOUT_US        (US_MAX_CM * 58U)
#define US_START_TIMEOUT_US  2000UL
#define US_READ_INTERVAL_MS  100UL

#define US_NO_READING   (-1.0f)
#define US_OUT_OF_RANGE ((float)US_MAX_CM + 1.0f)

void us_sensor_init();

// Call every loop; only the 10 us trigger pulse blocks.
void us_update(uint32_t now_ms);

// Returns true once per completed attempt, including invalid readings.
bool us_take_reading(float* distance_cm);

#endif
