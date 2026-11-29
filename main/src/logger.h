#ifndef LOGGER_H
#define LOGGER_H

#include <stdint.h>

#include "global.h"

/*
 * On-device sensor log in the ATmega328P's internal EEPROM (1 KB), so a run
 * on battery can be downloaded over USB afterwards. EEPROM survives power-off
 * and re-flashing the sketch.
 *
 * Each sample is packed into 7 bytes, so the log holds 145 samples:
 *   LOG_PERIOD_MS 400 -> ~58 s of recording
 *   LOG_PERIOD_MS 200 -> ~29 s
 *
 * Workflow (see README):
 *   1. Over USB, send 'e' at the boot prompt to erase and arm the log.
 *   2. Power up on battery. An armed log starts recording at boot and stops
 *      when full or when the power goes off.
 *   3. Plug USB back in and send 'd' at the boot prompt (or run
 *      tools/download_log.py) to get a CSV.
 * A log that is not armed is never overwritten, so plugging in to download
 * (which resets the board) cannot destroy the run.
 *
 * Enabled by EEPROM_LOG in global.h. Without it, these functions are empty and
 * the board boots straight into the main loop with no prompt.
 */

// Time between logged samples. Stored with the log, so the dump uses the
// period the run was recorded with even if this changes later.
#define LOG_PERIOD_MS 400UL

// Latest sensor values. Use the sensor read functions' error values
// (-1 for IR/ultrasonic) when a reading failed; they're logged as blanks.
struct LogSample {
    float yaw_deg;
    float ax_g, ay_g, az_g;
    float ir1_cm, ir2_cm;
    float us_cm;
};

#ifdef EEPROM_LOG

/*
 * Call once after hovercraft_init() (needs UART and the timer).
 * If the log is armed, starts recording and returns immediately.
 * Otherwise prints a prompt and waits 5 s for a command over UART:
 *   d = dump the log as CSV,  e = erase and arm,  q = continue booting.
 * Once a command arrives it stays at the prompt until 'q', so the fans
 * don't start while you're downloading.
 */
void logger_init();

// Call every main-loop iteration. Never waits on the EEPROM: it starts at
// most one byte write per call (~3.4 ms each, done in the background).
void logger_update(uint32_t now, const LogSample* sample);

bool logger_recording();

#else

inline void logger_init() {}
inline void logger_update(uint32_t, const LogSample*) {}
inline bool logger_recording() { return false; }

#endif // EEPROM_LOG

#endif
