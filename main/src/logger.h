#ifndef LOGGER_H
#define LOGGER_H

#include <stdint.h>
#include "global.h"

// Bump whenever firmware/parameters change between ground tests. Stored at
// arm time so a later reflash cannot relabel an old run.
#define TEST_BUILD_ID       1U
#define LOG_DURATION_MS     60000UL
#define LOG_PERIOD_MS       1000UL
#define LOG_RECORD_BYTES    11U
#define LOG_HEADER_BYTES    16U
#define LOG_SAMPLES         91U

// 1 KB EEPROM: 16-byte header + 91 x 11-byte records. Periodic snapshots
// cover the whole 60 s run; spare slots capture FSM changes immediately.
// Each record has an actual timestamp (10 ms units), not index * period.
// Writes are pumped one byte at a time while the EEPROM is ready. Nothing
// is overwritten at boot; only the explicit 'e' (arm) command erases a run.
// Legacy v3 logs remain downloadable until that command.
//
// Capture: wrapped yaw (360/256 deg), yaw rate (4 deg/s), servo (1 deg),
// both IRs + US (1 cm; missing blank, US 61 = beyond range), raw fan PWM,
// FSM state, steering mode and whether IMU data is less than 100 ms old.
// Acceleration/roll/pitch remain available through IMU_STREAM.

// Values 0..5 match the unchanged FsmState enum in fsm.h.
enum LogStateCode : uint8_t {
    LOG_MOVE = 0, LOG_BRAKE, LOG_TURN, LOG_STOP, LOG_CROSS, LOG_ADVANCE,
    LOG_BAR, LOG_DONE, LOG_TRIM, LOG_SENSOR
};

struct LogSample {
    float yaw_deg;
    float ax_g, ay_g, az_g;
    float ir1_cm, ir2_cm;
    float us_cm;
    float servo_deg;
    float yaw_rate_dps;
    uint8_t state;
    uint8_t steer_mode;
    uint8_t lift_pwm, thrust_pwm; // actual OCR0A/OCR0B, 0..255
    bool imu_fresh;
};

#ifdef EEPROM_LOG
// Always offers a 5 s boot window, even if armed. 'h' holds at the prompt,
// 'd' downloads, 'e' explicitly erases/arms, 'q' continues. Any recognized
// command except q keeps the fans off until q or a power cycle.
void logger_init();
void logger_start(uint32_t now); // armed logs only; t=0 is fan power-up
void logger_stop();             // next update captures final outputs and closes
void logger_update(uint32_t now, const LogSample* sample);
bool logger_recording();
#else
inline void logger_init() {}
inline void logger_start(uint32_t) {}
inline void logger_stop() {}
inline void logger_update(uint32_t, const LogSample*) {}
inline bool logger_recording() { return false; }
#endif

#endif
