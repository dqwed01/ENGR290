#ifndef STEERING_H
#define STEERING_H

#include <stdint.h>

#include "pins.h"

/*
 * Steers the hovercraft by swinging the thrust fan's servo. Uses the two IR
 * sensors, ~55 deg either side of straight ahead, plus the IMU yaw.
 *
 * steer_update() (going straight), three modes. All add yaw-rate damping: a
 * hovercraft has almost no rotational friction, so without it they oscillate.
 * IR balance and wall follow also damp the sideways slide, from how fast
 * their IR error changes (STEER_KD_IR, STEER_KD_WALL).
 *   IR balance (both walls within STEER_IR_CLOSE_CM, with hysteresis):
 *     err = (R - L) / (R + L). Turning the nose and drifting toward a wall
 *     both push err the same way, so one term fixes both.
 *   Wall follow (only one wall within STEER_IR_CLOSE_CM): keep
 *     STEER_WALL_CM from that wall, plus a pull back to the leg's heading so
 *     it slides over instead of pointing at the wall. Right after a 180 the
 *     inner IR looks past the divider tip, and balancing against that long
 *     reading steered the craft into the tip (run15).
 *     After a turn it also follows the outer wall (the side away from the
 *     turn, given to steer_init()) when no wall is close but the outer IR
 *     still reads one, up to STEER_IR_MAX_CM: the 180 leaves the craft over
 *     the divider tip line, ~30 cm too far from it (run19, run21).
 *   Heading hold: no wall close (an opening), or the craft is more than
 *     STEER_IR_MAX_OFF_DEG off the leg: hold a heading instead.
 *   No centering (STEER_OUTER_HIT): the craft hit the outer wall at the
 *     end of the turn or early in the leg. For the rest of the leg,
 *     heading hold on the leg's heading only, plus a small push off a wall
 *     it's nearly touching.
 * steer_to_heading() (turning): P on the heading error + yaw-rate damping.
 *
 * Everything is computed as a "turn right" amount, then mapped to the servo
 * through STEER_SERVO_SIGN.
 */

// ---- Wiring and signs (check these first, see steering.cpp) -----------------
#define STEER_IR_LEFT_PIN    IR_SENSOR1_PIN
#define STEER_IR_RIGHT_PIN   IR_SENSOR2_PIN

// Flip if the fan swings the wrong way.
#define STEER_SERVO_SIGN     (+1.0f)

// +1: yaw increases turning left (CCW seen from above). Checked on the craft.
#define STEER_YAW_SIGN       (+1.0f)

// Servo angle that makes the craft go straight.
#define STEER_TRIM_DEG       -3.0f

// ---- Going straight (steer_update) ------------------------------------------
// Servo deg per unit of IR error. err 0.18 is about 10 deg off the corridor.
#define STEER_KP_IR          60.0f

// Sideways damping for IR balance: servo deg per unit/s that the IR error
// changes. The error changes mostly because the craft slides sideways, and a
// hovercraft keeps sliding, so without this it slid through the center and
// across the corridor (run18, and the +/-25 deg weave in run14).
// Example (run18): the error went -0.38 -> 0 in ~0.5 s (+0.7/s) while the
// craft slid toward the outer wall -> 0.7 x 25 = 17 deg of right steer
// against the slide, before it got there.
// Still slides across: raise. Twitchy servo on a straight: lower.
#define STEER_KD_IR          25.0f

// The rate above is smoothed over this long (seconds). The IRs read in
// ~1 cm steps, and one step in a single 20 ms tick would otherwise kick
// the servo by up to ~45 deg. At 0.2 s a step kicks it ~4 deg.
#define STEER_LAT_RATE_TAU_S 0.2f

// Servo deg per deg/s of yaw rate (damping). Too low: it weaves. Too high:
// slow to correct.
#define STEER_KD_YAW_RATE    0.30f

// Servo deg per deg of heading error, in heading-hold mode.
#define STEER_KP_HEADING     1.0f

// Max servo deflection going straight. Keeps most of the thrust pointing
// forward.
#define STEER_MAX_DEG        45.0f

// A reading counts as "the wall beside the craft" only up to this. Longer
// readings are looking past something (the divider tip, down an opening).
// Corridors read 14-31 cm per side (run14); after the 180 the outer wall
// read ~40 and the inner IR, looking past the tip, 70-90 (run15).
#define STEER_IR_CLOSE_CM    50.0f

// IR balance starts once both readings are under STEER_IR_CLOSE_CM minus
// this (45 cm) and keeps going until one is over it plus this (55 cm), so a
// reading sitting near 50 can't flip the mode every tick. run17: the right
// IR sat at 49-51 and the servo jumped +22 / +3 / +27 between ticks.
#define STEER_IR_CLOSE_HYST_CM 5.0f

// Wall follow: distance to keep from the one wall in view. Centered in the
// first corridor each side reads ~20 cm.
// Example (run15, after the 180): left 40 cm -> 15 cm too far ->
// 15 x 1.5 = 22 deg of left steer, toward the outer wall.
#define STEER_WALL_CM        25.0f

// Wall follow: servo deg per cm off STEER_WALL_CM. It also steers back to
// the leg's heading at STEER_KP_HEADING (1 deg per deg), so the two balance
// out with the nose angled ~1.5 deg toward the wall per cm too far: 15 cm
// too far -> ~22 deg. Example (run17): 18 deg into the left wall at 22 cm
// -> 3 x 1.5 = 4.5 deg + 18 deg = 22 deg of right steer (it was 4.5).
// Weaves along the wall: lower. Too slow to move over: raise.
#define STEER_KP_WALL        1.5f

// Wall follow's sideways damping: servo deg per cm/s that the wall distance
// changes. Same strength as STEER_KD_IR (1 cm is ~0.036 of IR error in a
// ~55 cm corridor, x 25 = ~0.9).
// Example: closing on the wall at 15 cm/s -> 15 deg of steer away.
#define STEER_KD_WALL        1.0f

// Wall follow on the outer wall when it's further than STEER_IR_CLOSE_CM
// (after a turn): the most servo deg of pull toward it. Uncapped, 70 cm
// would ask for (70 - 25) x 1.5 = 67 deg, swinging the nose past
// STEER_IR_MAX_OFF_DEG. With the heading pull at 1 deg per deg, the nose
// settles about this many deg toward the wall and the craft slides over.
// Example (run21, after the 180): outer IR 63 cm -> 57 deg, capped to 15
// -> nose ~15 deg toward the outer wall. Under 50 cm the normal wall follow
// takes over. Too slow to cross: raise (keep under STEER_IR_MAX_OFF_DEG).
#define STEER_FAR_WALL_MAX_DEG 15.0f

// IR balance only makes sense roughly lined up with the corridor. Further
// than this off the leg's heading (set by steer_init()), steer back to that
// heading instead. run3 came out of a turn 35 deg off, and IR balance
// steered it back the way it came.
#define STEER_IR_MAX_OFF_DEG 20.0f

// ---- Leg heading (steer_update) ----------------------------------------------
// Heading hold (an opening, no wall close, or too far off the leg) aims at
// the leg's heading. Before, it held whatever yaw the craft last had while
// IR balance or wall follow ran, so a crooked moment right before the walls
// dropped out (e.g. after a turn) carried on as a straight but angled run.
// Comment out to go back to holding the last yaw.
#define STEER_HOLD_LEG_HEADING

// The leg's heading starts as a gyro estimate: the start yaw, then +/-180
// per turn. Gyro drift, or a craft placed crooked at the start, makes it
// point a few deg off the track. While IR balance is steady (centered and
// not sliding sideways, below), the leg's heading is slowly pulled to the
// yaw the craft actually has, since that's the heading that travels along
// the track. On the floor's slope that includes the nose-into-the-slope
// angle it needs to hold the center (fsm.h). Only steering uses it: the
// FSM's turn targets still come from the start yaw +/-180.
// Comment out to keep the gyro estimate for the whole leg.
#define STEER_LEG_ANCHOR

// Steady = all of these, for STEER_ANCHOR_MIN_MS in a row:
#define STEER_ANCHOR_ERR        0.05f   // |IR error| under this (~3 deg / a few cm off center)
#define STEER_ANCHOR_LAT_RATE   0.10f   // IR error changing slower than this per second
#define STEER_ANCHOR_YAW_RATE   10.0f   // rotating slower than this (deg/s)
#define STEER_ANCHOR_MIN_MS     300UL

// How fast the leg's heading follows once steady: ~63 % of the way in this
// many seconds. Shorter fixes a bad heading quicker but also follows a
// bad moment of IR more.
#define STEER_ANCHOR_TAU_S      1.0f

// The most the anchor may move the leg's heading from the gyro estimate
// (deg). A cap so a long run of bad IR readings can't swing it far.
#define STEER_ANCHOR_MAX_DEG    15.0f

// ---- After a turn (steer_update) ---------------------------------------------
// For STEER_POST_TURN_MS after each 180, the whole going-straight correction
// (IR balance, wall follow, heading hold, and all their damping) is
// multiplied by STEER_POST_TURN_GAIN and capped at STEER_POST_TURN_MAX_DEG
// instead of STEER_MAX_DEG. Scaling everything together keeps the balance
// between the terms (where the craft settles, e.g. the nose angle in the
// far-wall follow) and only makes it react harder and faster.
// Not used on the first leg. Off: gain 1.0 and STEER_POST_TURN_MAX_DEG =
// STEER_MAX_DEG (the gain alone still raises the servo cap).
// Still drifts after a turn: raise the gain. Weaves / overcorrects: lower it.
#define STEER_POST_TURN_GAIN     1.0f   // off (Minh-Tri had 1.5): untested, weave risk

// How long the stronger steering lasts after a 180 (from the start of the
// new leg, i.e. once Stop or Cross hands over to Move). 0 = the whole leg.
#define STEER_POST_TURN_MS       3000UL

// Max servo deflection while the stronger steering is on (STEER_MAX_DEG is
// 45). Keep it under ~60 or most of the thrust goes sideways.
#define STEER_POST_TURN_MAX_DEG  STEER_MAX_DEG   // off (Minh-Tri had 55)

// ---- Outer-wall hit after a turn (steer_update) ------------------------------
// At the end of a 180 the craft can overshoot into the outer wall (the left
// wall after a right turn, the right wall after a left turn). Centering it
// from there swings the nose toward the divider side, and that yaw carries
// on into the next turn. So after a hit on the outer wall, steering stops
// centering for the rest of the new leg: heading hold on the leg's heading
// only, plus a push off a wall it's nearly touching. A hit on the inner
// (divider) side changes nothing. Comment out to turn it off.
//
// A hit counts from late in Rotate to early in the new leg, and is kept
// through Stop and Cross until the leg starts:
//   Rotate: only once within STEER_HIT_ROTATE_DEG of the new leg's heading
//   Stop, Cross: always
//   Move: for STEER_HIT_WINDOW_MS
// The next turn's Rotate forgets it (steer_hit_arm()).
#define STEER_OUTER_HIT

// A hit is both of these within STEER_HIT_PAIR_MS of each other:
//  - the outer IR reads STEER_HIT_IR_CM or less. Under ~10 cm the IR reads
//    long (see STEER_IR_MIN_CM), so at contact it may not show: the
//    reading on the way in counts. run26: the nose hit the outer wall at
//    R 8.
//  - a sideways jolt away from the outer wall (the wall pushing the craft
//    back) of STEER_HIT_JOLT_G or more.
// STEER_HIT_JOLT_G is a guess: no log has ay yet. Record runs with
// IMU_STREAM and set it between the ay seen while moving normally and a
// hit's peak. Misses hits: lower it. Fires without a hit: raise it.
#define STEER_HIT_IR_CM      12.0f
#define STEER_HIT_JOLT_G     0.30f
#define STEER_HIT_PAIR_MS    300UL

// How far from the new leg's heading Rotate starts counting hits. Earlier
// in the turn the outer IR faces the back wall: runs 25-27 read 8-9 cm for
// ~1 s at ~90 deg into the turn as the front corner touched it, and that
// jolts the craft the same way as an outer-wall hit. At 45 deg left the
// outer IR (55 deg off the nose) is ~10 deg past square to the outer wall.
#define STEER_HIT_ROTATE_DEG 45.0f

// How long into the new leg a hit still counts. Counted from Move's first
// steer_update(), so after Stop it includes ~1.1-1.4 s of lift spin-up.
#define STEER_HIT_WINDOW_MS  4000UL

// After a hit: push off a wall only when it reads under this, at
// STEER_KP_WALL deg per cm. Kept small so the push doesn't swing the nose.
// Example: outer IR at 8 cm (the shortest valid reading) -> (12 - 8) x 1.5
// = 6 deg away from the wall.
#define STEER_HIT_PUSH_CM    12.0f

// Sign of ay for a push toward the craft's LEFT (what a hit on the right
// wall gives). +1 if the IMU's Y axis points left, which follows from X
// forward and yaw + CCW, but hasn't been checked on the craft.
// Bench check with IMU_STREAM: lift the craft's right side ~10 deg (left
// side down). ay should go negative, the same sign as a push to the right.
// Goes positive: flip this.
#define STEER_AY_LEFT_SIGN   (+1.0f)

// ---- Turning (steer_to_heading) ---------------------------------------------
// Servo deg per deg of heading error.
#define STEER_KP_TURN        1.5f

// Max servo deflection in a turn (the servo allows up to SERVO_MAX_ANGLE,
// 80). The fan is at the front, so over a 180 the craft also slides toward
// the turn side by ~2cos(angle) and back down the course by ~2sin(angle)
// (in units of the fan's push): 60 deg -> 1.00 / 1.73, 75 -> 0.52 / 1.93.
// run8 at 60: slid too far over and the tail hit the outer top corner.
#define STEER_TURN_MAX_DEG   52.0f

// Max deflection while the turn still has to go left. At the same
// deflection the craft pivots much harder to the left, with less forward
// motion, and comes around onto the divider tip (seen on the craft). With
// the trim (-3) the servo went to -78 on left turns but only +72 on right
// ones. 55 -> servo -58. Braking (the servo reversed) and right turns keep
// STEER_TURN_MAX_DEG.
// Still too sharp / hits the tip: lower. Swings too wide into the top wall: raise.
#define STEER_TURN_LEFT_MAX_DEG 80.0f

// Servo deg per deg/s of yaw rate (damping), in turns. The servo starts
// reversing (braking) when the rate exceeds KP_TURN / KD_TURN x the angle
// left, i.e. 1.25 x angle left: at 165 deg/s that's 130 deg before the end.
// A model fitted to run7 (~270 deg/s^2 at full reverse, ~0.2 s lag)
// predicted overshoots of ~100 deg at 0.6, ~9 at 1.1 and ~2 at 1.2; 0.6
// overshot ~100 on the craft. Overshoots: raise. Stops short and creeps in:
// lower.
#define STEER_KD_TURN        1.2f

// ---- IR validity ------------------------------------------------------------
// The GP2Y0A21 is good for ~10-80 cm. Outside these limits the wall counts
// as missing. Under ~10 cm the sensor's curve folds back and reads far, so
// don't let the craft get that close.
#define STEER_IR_MIN_CM      8.0f

// Keep well under ~99 cm, the most adc_to_cm() can return (it clamps the ADC
// at 80): the FSM's "one side open" rule needs a reading past this, and an
// open side reads in the 90s.
#define STEER_IR_MAX_CM      85.0f

enum SteerMode {
    STEER_IR = 0,     // both walls close: IR balance + yaw damping
    STEER_HEADING,    // no wall close: hold last good yaw. Or off the
                      // leg's heading: steer back to it
    STEER_WALL,       // one wall close, or only the outer wall in range
                      // after a turn: keep STEER_WALL_CM from it
    STEER_NO_CENTER   // hit the outer wall right after a turn: leg's
                      // heading only for the rest of the leg (STEER_OUTER_HIT)
};

// Call at the start of each leg. Centers the servo (plus trim) and uses
// yaw_deg as the initial heading to hold and as the leg's heading.
// outer_side: the side of the outer wall after a turn, +1 = left,
// -1 = right; 0 when unknown (first leg). A nonzero outer_side also starts
// the stronger post-turn steering (STEER_POST_TURN_GAIN).
void steer_init(float yaw_deg, int8_t outer_side);

// STEER_OUTER_HIT: call when a turn's Rotate starts. Forgets the last
// leg's hit and starts watching for this one. outer_side as for
// steer_init(): the side the new leg's outer wall will be on.
void steer_hit_arm(int8_t outer_side);

// STEER_OUTER_HIT: call every tick of Rotate, Stop and Cross (Move does it
// in steer_update()). counts = false while a hit can't count yet (early in
// Rotate): the readings are dropped, not saved for later.
void steer_hit_watch(float ir_left_cm, float ir_right_cm, bool counts, uint32_t now_ms);

// Call at a fixed period (e.g. every 20 ms). ir_left_cm / ir_right_cm come
// from ifr_read() (-1 on a failed read), yaw_deg is the integrated yaw from
// imu_read(). Writes the servo and returns the angle it set.
float steer_update(float ir_left_cm, float ir_right_cm, float yaw_deg, uint32_t now_ms);

// Turn toward target_yaw_deg (same units and sign as imu_read() yaw) at up
// to STEER_TURN_MAX_DEG of deflection, with the same yaw-rate damping as going
// straight so the craft slows its rotation before the target. Call at the
// same fixed period as steer_update(). Returns the servo angle set.
float steer_to_heading(float target_yaw_deg, float yaw_deg, uint32_t now_ms);

SteerMode steer_mode();

#endif
 