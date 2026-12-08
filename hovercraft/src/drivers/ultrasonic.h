#ifndef ULTRASONIC_H
#define ULTRASONIC_H

#include "../config.h"

// us_read_cm() results that aren't distances
#define US_NO_READING    (-1.0f)                    // busy or no response
#define US_OUT_OF_RANGE  ((float)US_MAX_CM + 1.0f)  // nothing within US_MAX_CM

void us_init();

// Distance (cm) to whatever is above the sensor. Blocks for up to ~5.5 ms.
float us_read_cm();

#endif
