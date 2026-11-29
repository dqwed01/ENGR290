#ifndef STEERING_H
#define STEERING_H

#include <stdint.h>

#include "pins.h"

/*
 * Keeps the hovercraft going straight down a corridor by swinging the thrust
 * fan's servo. Uses the two IR sensors, mounted 45 deg either side of the
 * centerline, plus the IMU yaw.
 *
 * IR balance: err = (dR - dL) / (dR + dL)
 *   Centered between the walls, this is exactly tan(heading error), whatever
 *   the corridor width. Drifting toward a wall pushes it the same way, so one
 *   term corrects both heading and lateral offset.
 * Damping: the yaw rate from the IMU. A hovercraft has almost no rotational
 *   friction, so without this the IR term alone will oscillate.
 * Fallback: when a wall is out of IR range (gap, opening), hold the yaw from
 *   the last time both walls were seen instead of steering into the gap.
 *
 * Everything below is computed as "turn right" amount, then mapped to the
 * servo through STEER_SERVO_SIGN.
 */

// ---- Wiring / sign conventions (check these first, see steering.cpp) -------
#define STEER_IR_LEFT_PIN    IR_SENSOR1_PIN
#define STEER_IR_RIGHT_PIN   IR_SENSOR2_PIN
#define STEER_SERVO_SIGN     (+1.0f)  // flip if the fan swings the wrong way
#define STEER_YAW_SIGN       (+1.0f)  // +1: yaw increases turning left (CCW from above). Checked on the craft
#define STEER_TRIM_DEG       0.0f     // servo angle that makes the craft go straight

// ---- Gains (starting guesses, tune on the course) --------------------------
#define STEER_KP_IR          60.0f    // servo deg per unit IR error (err 0.18 ~ 10 deg off)
#define STEER_KD_YAW_RATE    0.25f    // servo deg per deg/s of yaw rate
#define STEER_KP_HEADING     1.0f     // servo deg per deg of yaw error (fallback mode)
#define STEER_MAX_DEG        35.0f    // deflection limit, keeps most thrust pointing forward

// ---- Turning (steer_to_heading) ---------------------------------------------
#define STEER_KP_TURN        1.5f     // servo deg per deg of heading error
#define STEER_TURN_MAX_DEG   60.0f    // more deflection than going straight for a tight turn
// Steer on the heading the craft will have this far ahead (yaw + rate x lead),
// so it starts unwinding the spin before reaching the target and counter-steers
// if it's still rotating fast. Higher = brakes earlier. Overshoots: raise it.
// Stops short and creeps in: lower it
#define STEER_TURN_LEAD_S    0.4f

// ---- IR validity ------------------------------------------------------------
// GP2Y0A21 is good for ~10-80 cm. Beyond STEER_IR_MAX_CM the wall is treated
// as missing. Under 10 cm the sensor's curve folds back and reads far, so
// don't let the craft get that close to a wall.
#define STEER_IR_MIN_CM      8.0f
#define STEER_IR_MAX_CM      70.0f

enum SteerMode {
    STEER_IR = 0,     // both walls visible: IR balance + yaw damping
    STEER_HEADING     // a wall is missing: hold last good yaw
};

// Call once after hovercraft_init(). Centers the servo (plus trim) and uses
// yaw_deg as the initial heading to hold.
void steer_init(float yaw_deg);

// Call at a fixed period (e.g. every 20 ms). ir_left_cm / ir_right_cm come
// from ifr_read() (-1 on a failed read), yaw_deg is the integrated yaw from
// imu_read(). Writes the servo and returns the angle it set.
float steer_update(float ir_left_cm, float ir_right_cm, float yaw_deg, uint32_t now_ms);

// Turn toward target_yaw_deg (same units and sign as imu_read() yaw) at up
// to STEER_TURN_MAX_DEG of deflection. Steers on the heading predicted
// STEER_TURN_LEAD_S ahead, so the craft slows its rotation before the target
// instead of overshooting. Call at the same fixed period as steer_update().
// Returns the servo angle set.
float steer_to_heading(float target_yaw_deg, float yaw_deg, uint32_t now_ms);

SteerMode steer_mode();

// CCW-positive yaw rate (deg/s) from the last steer_update() /
// steer_to_heading() call
float steer_yaw_rate();

#endif
