#ifndef LOGGER_H
#define LOGGER_H

#include <stdint.h>

#include "global.h"

/*
 * On-device sensor log in the ATmega328P's internal EEPROM (1 KB), so a run
 * on battery can be downloaded over USB afterwards. EEPROM survives power-off
 * and re-flashing the sketch.
 *
 * Logs servo angle, yaw and both IR distances, one byte each, so the log
 * holds 254 samples. They're spread over LOG_DURATION_MS from fan power-up:
 * 15 s -> one every 60 ms (LOG_PERIOD_MS). These are what the steering and
 * turning use; the accelerometer isn't logged (stream it with IMU_STREAM).
 *
 * Workflow (see README):
 *   1. Over USB, send 'e' at the boot prompt to erase and arm the log.
 *   2. Power up on battery. An armed log starts recording when the fans
 *      power up (logger_start()) and stops after LOG_DURATION_MS or when the
 *      power goes off.
 *   3. Plug USB back in and send 'd' at the boot prompt (or run
 *      tools/download_log.py) to get a CSV.
 * A log that is not armed is never overwritten, so plugging in to download
 * (which resets the board) cannot destroy the run.
 *
 * Enabled by EEPROM_LOG in global.h. Without it, these functions are empty and
 * the board boots straight into the main loop with no prompt.
 */

// How long to record, from logger_start(). The 145 samples are spread evenly
// over it, so a shorter run gives finer timing. The period is stored with the
// log, so the dump uses the one the run was recorded with.
#define LOG_DURATION_MS  15000UL
#define LOG_SAMPLES      254U    // what fits in the EEPROM at 4 bytes each
#define LOG_PERIOD_MS    ((LOG_DURATION_MS + LOG_SAMPLES - 1) / LOG_SAMPLES)  // 60 ms

// Latest sensor values. Use the sensor read functions' error values
// (-1 for IR/ultrasonic) when a reading failed; IR is logged as a blank.
// ax/ay/az and us_cm are streamed (IMU_STREAM, US_STREAM) but not logged.
struct LogSample {
    float yaw_deg;
    float ax_g, ay_g, az_g;
    float ir1_cm, ir2_cm;
    float us_cm;
    float servo_deg;   // servo_get_angle()
};

#ifdef EEPROM_LOG

/*
 * Call once after hovercraft_init() (needs UART and the timer).
 * If the log is armed, returns immediately; recording waits for
 * logger_start(). Otherwise prints a prompt and waits 5 s for a command over UART:
 *   d = dump the log as CSV,  e = erase and arm,  q = continue booting.
 * Once a command arrives it stays at the prompt until 'q', so the fans
 * don't start while you're downloading.
 */
void logger_init();

// Call when the fans power up. Starts recording if the log is armed; does
// nothing otherwise. An armed log stays armed until this is called, so a
// boot that never starts the fans (e.g. plugging in USB) doesn't use it up.
void logger_start(uint32_t now);

// Call every main-loop iteration. Never waits on the EEPROM: it starts at
// most one byte write per call (~3.4 ms each, done in the background).
void logger_update(uint32_t now, const LogSample* sample);

bool logger_recording();

#else

inline void logger_init() {}
inline void logger_start(uint32_t) {}
inline void logger_update(uint32_t, const LogSample*) {}
inline bool logger_recording() { return false; }

#endif // EEPROM_LOG

#endif
