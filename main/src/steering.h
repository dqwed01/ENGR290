#ifndef STEERING_H
#define STEERING_H

#include <stdint.h>

#include "pins.h"

/*
 * Steers the hovercraft by swinging the thrust fan on the servo, using the
 * two IR sensors (~55 deg either side of straight ahead) and the IMU yaw.
 * Every correction is computed as a "turn right" amount in servo degrees.
 *
 * steer_update() (going straight) picks one mode per tick:
 *   IR balance:   both walls within STEER_IR_CLOSE_CM.
 *                 err = (R - L) / (R + L). Turning the nose and drifting
 *                 toward a wall both push err the same way, so one term
 *                 corrects both.
 *   Wall follow:  only one wall close, or (after a turn) only the outer wall
 *                 in range: keep STEER_WALL_CM from it while steering back
 *                 to the leg's heading.
 *   Heading hold: no wall close, or more than STEER_IR_MAX_OFF_DEG off the
 *                 leg's heading: steer to the leg's heading.
 *   No centering: the craft hit the outer wall at the end of a turn. Hold
 *                 the leg's heading for the rest of the leg, with a small
 *                 push off a wall it's nearly touching. Centering from there
 *                 swings the nose toward the divider and carries that yaw
 *                 into the next turn.
 * Every mode adds yaw-rate damping: a hovercraft has almost no rotational
 * friction. IR balance and wall follow also damp the sideways slide.
 *
 * steer_to_heading() (turning): P on the heading error + yaw-rate damping.
 */

// ---- Wiring and signs ---------------------------------------------------------
#define STEER_IR_LEFT_PIN    IR_SENSOR1_PIN
#define STEER_IR_RIGHT_PIN   IR_SENSOR2_PIN
#define STEER_SERVO_SIGN     (+1.0f)   // +1: positive servo angle turns the nose right
#define STEER_YAW_SIGN       (+1.0f)   // +1: yaw increases turning left (CCW from above)
#define STEER_TRIM_DEG       -3.0f     // servo angle that makes the craft go straight

// ---- Going straight (steer_update) --------------------------------------------
#define STEER_KP_IR          60.0f     // servo deg per unit of IR error (0.18 ~ 10 deg off)
#define STEER_KD_IR          25.0f     // servo deg per unit/s of IR error change
#define STEER_LAT_RATE_TAU_S 0.2f      // smoothing on that rate (s): the IRs read in ~1 cm steps
#define STEER_KD_YAW_RATE    0.30f     // servo deg per deg/s of yaw rate
#define STEER_KP_HEADING     1.0f      // servo deg per deg of heading error
#define STEER_MAX_DEG        45.0f     // max deflection going straight

// A reading counts as the wall beside the craft only up to this. Longer
// readings look past the divider tip or down an opening.
#define STEER_IR_CLOSE_CM    50.0f

// IR balance starts once both readings are under 45 cm and stops once one is
// over 55 cm, so a reading near 50 cm can't switch the mode every tick.
#define STEER_IR_CLOSE_HYST_CM 5.0f

// Wall follow: keep this distance from the wall, at STEER_KP_WALL servo deg
// per cm off it. With the heading term at 1 deg per deg, the nose settles
// ~1.5 deg toward the wall per cm too far. Example: 15 cm too far -> ~22 deg.
#define STEER_WALL_CM        25.0f
#define STEER_KP_WALL        1.5f
#define STEER_KD_WALL        1.0f      // servo deg per cm/s closing on the wall

// Following the outer wall from beyond STEER_IR_CLOSE_CM (after a turn): cap
// on the pull toward it, so the nose angles at most this far toward the wall.
#define STEER_FAR_WALL_MAX_DEG 15.0f

// Further than this off the leg's heading, IR balance means nothing: hold the
// heading instead.
#define STEER_IR_MAX_OFF_DEG 20.0f

// ---- Leg heading anchor -------------------------------------------------------
// The leg's heading starts as the start yaw +/-180 per turn. Gyro drift or a
// crooked start puts it a few deg off the track. While IR balance is steady
// (centered, not sliding, not rotating) for STEER_ANCHOR_MIN_MS, the leg's
// heading follows the yaw the craft actually travels with, at most
// STEER_ANCHOR_MAX_DEG from the start estimate. Turn targets don't use it.
#define STEER_ANCHOR_ERR        0.05f   // |IR error| under this
#define STEER_ANCHOR_LAT_RATE   0.10f   // IR error changing slower than this per second
#define STEER_ANCHOR_YAW_RATE   10.0f   // deg/s
#define STEER_ANCHOR_MIN_MS     300UL
#define STEER_ANCHOR_TAU_S      1.0f    // time constant of the pull (s)
#define STEER_ANCHOR_MAX_DEG    15.0f

// ---- Outer-wall hit after a turn ----------------------------------------------
// A hit is the outer IR reading STEER_HIT_IR_CM or less and a sideways jolt
// away from the outer wall of STEER_HIT_JOLT_G or more, within
// STEER_HIT_PAIR_MS of each other. It counts from STEER_HIT_ROTATE_DEG before
// the end of Rotate, through Stop and Cross, to STEER_HIT_WINDOW_MS into the
// new leg. Earlier in Rotate the outer IR faces the back wall.
#define STEER_HIT_IR_CM      12.0f
#define STEER_HIT_JOLT_G     0.30f
#define STEER_HIT_PAIR_MS    300UL
#define STEER_HIT_ROTATE_DEG 45.0f
#define STEER_HIT_WINDOW_MS  4000UL
#define STEER_HIT_PUSH_CM    12.0f      // after a hit, push off a wall closer than this
#define STEER_AY_LEFT_SIGN   (+1.0f)    // +1: the IMU's Y axis points left

// ---- Turning (steer_to_heading) -----------------------------------------------
#define STEER_KP_TURN        1.5f       // servo deg per deg of heading error
#define STEER_KD_TURN        1.2f       // servo deg per deg/s of yaw rate

// Max deflection in a turn. The fan is at the front, so a larger angle also
// slides the craft further toward the turn side.
#define STEER_TURN_MAX_DEG   52.0f

// ---- IR validity --------------------------------------------------------------
// The GP2Y0A21 is good for ~10-80 cm. Under ~10 cm its curve folds back and
// reads far. The max stays under the ~99 cm adc_to_cm() can return, since an
// open side reads in the 90s.
#define STEER_IR_MIN_CM      8.0f
#define STEER_IR_MAX_CM      85.0f

// Call at the start of each leg with the leg's heading. outer_side: the side
// of the outer wall after a turn, +1 = left, -1 = right, 0 = first leg.
void steer_init(float yaw_deg, int8_t outer_side);

// Call when a turn's Rotate starts: forgets the last leg's outer-wall hit and
// starts watching for this one on outer_side.
void steer_hit_arm(int8_t outer_side);

// Call every tick of Rotate, Stop and Cross (Move does it in steer_update()).
// counts = false while a hit can't count yet.
void steer_hit_watch(float ir_left_cm, float ir_right_cm, bool counts, uint32_t now_ms);

// Going straight. Call every control tick. IR readings from ifr_read(),
// yaw from imu_read(). Sets the servo and returns its angle.
float steer_update(float ir_left_cm, float ir_right_cm, float yaw_deg, uint32_t now_ms);

// Turn toward target_yaw_deg. Sets the servo and returns its angle.
float steer_to_heading(float target_yaw_deg, float yaw_deg);

#endif
