#ifndef GLOBAL_H
#define GLOBAL_H

#include <stdint.h>

/*
 * Build options. Every .cpp that checks one of these must include this file:
 * the Arduino build compiles each file on its own, so a missing include
 * silently reads the option as off.
 */

// ---- What the board does ----------------------------------------------------
// Course run: straight legs, ultrasonic bar clearance + U-turns (fsm.h).
// Off: sensor mode, fans off, sensors read for the streams/log below.
#define COURSE_TEST

// Trim check (needs COURSE_TEST too): the same start-up, but no FSM and no
// steering or bar response. Lift on, Move thrust (TRIM_TEST_THRUST_PERCENT
// in main.ino), and the servo held at STEER_TRIM_DEG for the whole run. Run it on open floor
// with EEPROM_LOG and read the yaw: if it turns right (yaw falling), lower
// STEER_TRIM_DEG; if it turns left, raise it.
// #define TRIM_TEST

// ---- Live stream over USB ---------------------------------------------------
// One Serial Plotter line at 10 Hz with a section for each sensor enabled
// here (see uart.h). Never blocks the main loop. Record with
// tools/stream_sensors.py
// #define IMU_STREAM      // yaw, roll, pitch, ax/ay/az
// #define IR_STREAM       // ir1, ir2 (cm)
// #define IR_RAW_STREAM   // ir1_raw, ir2_raw (cm): IR before the moving average
// #define US_STREAM       // us (cm)

// ---- On-device log ----------------------------------------------------------
// Every sensor logged to EEPROM, downloaded over USB after a run (see
// logger.h). Independent of the stream options above
#define EEPROM_LOG

// ---- Debugging --------------------------------------------------------------
// Text prints from every sensor read, steering step and FSM change. Blocking,
// and not plotter format
// #define DEBUG_VERBOSE

// ---- Hardware -----------------------------------------------------------------
// ADC reference: AVCC by default (~4.6 V on USB, what adc_to_cm() assumes).
// Define to use the external AREF pin instead; it floats if nothing is wired to it
#define ADC_REF_AREF

// Checks for combinations that don't work well are in main.ino

#endif
