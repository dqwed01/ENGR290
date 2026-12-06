#include <avr/io.h>
#include <stdio.h>
#include <stdlib.h>
#include <math.h>

#include "src/pins.h"
#include "src/servo.h"
#include "src/steering.h"
#include "src/global.h"
#include "src/uart.h"
#include "src/imu.h"

/*
 * Bench check for the sign defines in steering.h (lift fan off, servo powered):
 *   1. Hold a hand ~15 cm in front of the LEFT sensor, the right one open
 *      (~30 cm). The fan should swing so it would turn the nose RIGHT.
 *      Wrong way: flip STEER_SERVO_SIGN. Nothing happens: check that the
 *      pins aren't swapped (STEER_IR_LEFT_PIN / STEER_IR_RIGHT_PIN).
 *   2. With both sensors blocked equally, rotate the craft by hand to the
 *      LEFT (CCW). The fan should swing the same way as in step 1, pushing
 *      back against the rotation. Opposite: flip STEER_YAW_SIGN.
 * Then find STEER_TRIM_DEG: lift on, thrust low, gains at 0, adjust until
 * the craft goes straight on its own.
 */

static float held_yaw = 0;        // heading to hold in STEER_HEADING mode
static float leg_yaw = 0;         // heading of this leg, from steer_init()
static SteerMode mode = STEER_IR;
static int8_t outer_side = 0;     // +1 = left, -1 = right, 0 = unknown (first leg)

// Sideways damping: how fast the IR error (or the followed wall's distance)
// is changing, smoothed. Mostly the craft's sideways speed
#define LAT_NONE       0
#define LAT_BALANCE    1
#define LAT_LEFT_WALL  2
#define LAT_RIGHT_WALL 3
static uint8_t lat_src = LAT_NONE;  // what lat_prev measures; a change restarts it
static float lat_prev = 0;
static uint32_t lat_prev_ms = 0;
static float lat_rate = 0;          // per second, smoothed over STEER_LAT_RATE_TAU_S

// Smoothed rate of change of value. Restarts at 0 when the source changes
// (switching mode or wall), since the old and new values don't compare
static float lateral_rate(uint8_t src, float value, uint32_t now_ms){
    if (src != lat_src) {
        lat_src = src;
        lat_prev = value;
        lat_prev_ms = now_ms;
        lat_rate = 0;
        return 0;
    }
    float dt = (uint32_t)(now_ms - lat_prev_ms) * 0.001f;
    if (dt <= 0) return lat_rate;
    float raw = (value - lat_prev) / dt;
    lat_rate += dt / (STEER_LAT_RATE_TAU_S + dt) * (raw - lat_rate);
    lat_prev = value;
    lat_prev_ms = now_ms;
    return lat_rate;
}

// Close enough to be the wall beside the craft, not a reading past the
// divider tip or down the corridor
static bool ir_close(float cm){
    return cm >= STEER_IR_MIN_CM && cm <= STEER_IR_CLOSE_CM;
}

// Both walls close enough for IR balance. Hysteresis around
// STEER_IR_CLOSE_CM: start below it - STEER_IR_CLOSE_HYST_CM, keep going
// until above it + STEER_IR_CLOSE_HYST_CM. Without it a reading sitting at
// ~50 cm flipped the mode every tick (run17: servo +22 / +3 / +27)
static bool both_close(float left_cm, float right_cm){
    float limit = (mode == STEER_IR) ? STEER_IR_CLOSE_CM + STEER_IR_CLOSE_HYST_CM
                                     : STEER_IR_CLOSE_CM - STEER_IR_CLOSE_HYST_CM;
    return left_cm >= STEER_IR_MIN_CM && left_cm <= limit &&
           right_cm >= STEER_IR_MIN_CM && right_cm <= limit;
}

// In range for following the outer wall from far away (STEER_IR_MAX_CM)
static bool valid_far(float cm){
    return cm >= STEER_IR_MIN_CM && cm <= STEER_IR_MAX_CM;
}

// Wall follow, as a turn-right amount. Keep STEER_WALL_CM from the wall:
// further -> steer toward it, closer -> away. far caps the pull toward it at
// STEER_FAR_WALL_MAX_DEG (outer wall seen past STEER_IR_CLOSE_CM).
static float follow_wall(bool left_wall, float cm, bool far, float yaw_ccw, uint32_t now_ms){
    float pull = STEER_KP_WALL * (cm - STEER_WALL_CM);  // > 0: too far, steer toward
    if (far && pull > STEER_FAR_WALL_MAX_DEG) pull = STEER_FAR_WALL_MAX_DEG;
    // Damping: closing on the wall fast -> steer away harder
    pull += STEER_KD_WALL * lateral_rate(left_wall ? LAT_LEFT_WALL : LAT_RIGHT_WALL, cm, now_ms);
    // Toward the left wall is a left (negative) turn
    float turn_right = left_wall ? -pull : pull;
    // ...and steer back toward the leg's heading, so it slides over
    // roughly parallel instead of pointing at the wall (run17: 18 deg
    // into the left wall at 22 cm, and the distance alone gave only
    // 4 deg of correction)
    turn_right += STEER_KP_HEADING * (yaw_ccw - leg_yaw);
    return turn_right;
}

static float clampf(float x, float limit){
    if (x > limit)  return limit;
    if (x < -limit) return -limit;
    return x;
}

// CCW-positive yaw rate (deg/s) from the gyro, smoothed (see imu.h)
static float yaw_rate_ccw(){
    return STEER_YAW_SIGN * imu_yaw_rate_dps();
}

// turn_right > 0 turns the nose right. Clamps, maps to the servo, writes it.
static float apply(float turn_right, float limit_deg){
    turn_right = clampf(turn_right, limit_deg);
    float angle = STEER_TRIM_DEG + STEER_SERVO_SIGN * turn_right;
    servo_set_angle(angle);
    return angle;
}

void steer_init(float yaw_deg, int8_t outer){
    held_yaw = STEER_YAW_SIGN * yaw_deg;
    leg_yaw = held_yaw;
    outer_side = outer;
    // Not IR balance yet: it has to start below the lower hysteresis limit
    // (after a 180 the inner IR can read ~50 cm past the divider tip)
    mode = STEER_HEADING;
    lat_src = LAT_NONE;
    servo_set_angle(STEER_TRIM_DEG);
}

float steer_update(float ir_left_cm, float ir_right_cm, float yaw_deg, uint32_t now_ms){
    float yaw_ccw = STEER_YAW_SIGN * yaw_deg;

    // Rotating left (CCW) needs a right correction.
    float turn_right = STEER_KD_YAW_RATE * yaw_rate_ccw();

    if (fabsf(yaw_ccw - leg_yaw) > STEER_IR_MAX_OFF_DEG) {
        // Too crooked for IR balance to mean anything: steer back to the leg
        mode = STEER_HEADING;
        lat_src = LAT_NONE;
        held_yaw = leg_yaw;
        turn_right += STEER_KP_HEADING * (yaw_ccw - held_yaw);
    } else if (both_close(ir_left_cm, ir_right_cm)) {
        mode = STEER_IR;
        // > 0 when the nose points left or the craft sits closer to the
        // left wall: both need a right turn.
        float err = (ir_right_cm - ir_left_cm) / (ir_right_cm + ir_left_cm);
        turn_right += STEER_KP_IR * err;
        // Damping: err growing (sliding toward the left wall) -> more right.
        // Without it the craft slides through the center and across (run18)
        turn_right += STEER_KD_IR * lateral_rate(LAT_BALANCE, err, now_ms);
        held_yaw = yaw_ccw;  // remember the heading while the walls agree
    } else if (ir_close(ir_left_cm) || ir_close(ir_right_cm)) {
        mode = STEER_WALL;
        // Only one wall beside the craft (run15: after the 180 the right IR
        // looked past the divider tip, read 70-90 cm, and IR balance steered
        // into the tip). Follow that wall (the nearer one if both are inside
        // the hysteresis band)
        bool left_wall = ir_close(ir_left_cm) &&
                         (!ir_close(ir_right_cm) || ir_left_cm <= ir_right_cm);
        turn_right += follow_wall(left_wall, left_wall ? ir_left_cm : ir_right_cm,
                                  false, yaw_ccw, now_ms);
        held_yaw = yaw_ccw;
    } else if (outer_side != 0 &&
               valid_far((outer_side > 0) ? ir_left_cm : ir_right_cm)) {
        mode = STEER_WALL;
        // No wall close, but the outer wall is in range: after a 180 the
        // craft sits over the divider tip line, ~30 cm too far from it, and
        // heading hold drove straight down that line (run19, run21). Only
        // the outer side is trusted this far out: the inner IR looks past
        // the tip (run15)
        bool left_wall = outer_side > 0;
        turn_right += follow_wall(left_wall, left_wall ? ir_left_cm : ir_right_cm,
                                  true, yaw_ccw, now_ms);
        held_yaw = yaw_ccw;
    } else {
        mode = STEER_HEADING;
        lat_src = LAT_NONE;
        // Yawed left of the held heading -> turn right
        turn_right += STEER_KP_HEADING * (yaw_ccw - held_yaw);
    }

    float angle = apply(turn_right, STEER_MAX_DEG);

    #ifdef DEBUG_VERBOSE
    char a[8], l[8], r[8], line[48];
    dtostrf(angle, 1, 1, a);
    dtostrf(ir_left_cm, 1, 1, l);
    dtostrf(ir_right_cm, 1, 1, r);
    sprintf(line, "steer:%s L:%s R:%s mode:%u\n", a, l, r, mode);
    UART_transmit(line);
    #endif

    return angle;
}

float steer_to_heading(float target_yaw_deg, float yaw_deg, uint32_t now_ms){
    (void)now_ms;
    // Left of the target (CCW error > 0) -> turn right, and damp the rotation
    float error_ccw = STEER_YAW_SIGN * (yaw_deg - target_yaw_deg);
    float turn_right = STEER_KP_TURN * error_ccw + STEER_KD_TURN * yaw_rate_ccw();
    // Target to the left and steering left: the smaller left limit. A right
    // turn braking with the servo reversed to the left keeps the full limit
    if (error_ccw < 0 && turn_right < -STEER_TURN_LEFT_MAX_DEG)
        turn_right = -STEER_TURN_LEFT_MAX_DEG;
    return apply(turn_right, STEER_TURN_MAX_DEG);
}

SteerMode steer_mode(){
    return mode;
}
