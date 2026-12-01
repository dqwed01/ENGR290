#ifndef FSM_H
#define FSM_H

#include <stdint.h>

/*
 * Hovercraft FSM from docs/fsm/fsm.plantuml: Move <-> Turn. The bar check
 * (lift fan off) isn't implemented yet, and the lift fan stays at the duty
 * main.ino sets.
 *
 * Move: go straight with steer_update(). Turn condition: an opening on one
 *   side (see FSM_OPEN_SUM_CM) for FSM_CONFIRM_MS. The open side is the
 *   turn direction.
 * Turn: the course's U-turn is two 90 deg bends back to back, done as one
 *   continuous rotation. A split version (rotate to 90, hold it to slide
 *   across, rotate to 180) was tried after run1 (2nd) and dropped: turning
 *   to 90 eased the fan back ~50 deg early and stalled the spin.
 *   APPROACH  hold the heading for FSM_TURN_DELAY_MS so the craft is into
 *             the opening before it turns
 *   TURN      rotate straight to entry heading +/-180. The servo stays at
 *             full deflection until the yaw-rate damping eases it off
 *             approaching 180
 *   ALIGN     move condition: yaw ~ 180 turned (TURN done) and IRx ~ IRy
 * Every Turn stage has a timeout that moves on to the next stage, so a
 * missed reading can't leave the craft spinning in place.
 */

// ---- Lift fan during the turn ------------------------------------------------
#define FSM_REGULAR_LIFT_PERCENT  80
#define FSM_APPROACH_LIFT_PERCENT  60 // Reduce lift to slow down

// ---- Thrust ---------------------------------------------------------------
#define FSM_MOVE_THRUST_PERCENT  50   // lower = slower into the turn: less upward drift into the
                                      // top wall, and lower when the braking half of the turn
                                      // pushes up and over into the outer corner
#define FSM_TURN_THRUST_PERCENT  60   // lower = slower into the bend, but less turning force

// ---- Turn condition (Move -> Turn) ---------------------------------------
// An opening is either:
//  - left + right rising FSM_OPEN_SUM_CM above its running average. Between
//    two walls the sum barely changes with where the craft sits (drifting
//    toward one wall shortens one reading and lengthens the other); at the
//    opening the open side climbs. With the IRs at 55 deg the open side
//    peaks at only ~76 cm (it sees the top wall), so a ratio or the
//    STEER_IR_MAX_CM rule alone can miss it. Turns toward the longer side
//  - or one side past STEER_IR_MAX_CM while the other still sees a wall
#define FSM_OPEN_SUM_CM       25.0f   // hand test: ~59 cm between walls, ~107 at the opening
#define FSM_SUM_ALPHA         0.02f   // running average of the sum, per 20 ms tick (~1 s)
#define FSM_OPEN_MAX_OFF_DEG  20.0f   // ignore both rules when yaw is more than this off the leg's
                                      // heading: crooked, one IR reads long (run1 2nd: false turn
                                      // 38 deg off; run5: false turn 125 deg off)
#define FSM_CONFIRM_MS        40UL   // condition must hold this long (filters noise)
#define FSM_MOVE_MIN_MS       1500UL  // no new turn this soon after starting or finishing one
#define FSM_TURN_DELAY_MS     0UL   // keep going straight this long into the opening before turning

// ---- Turn stages ------------------------------------------------------------
#define FSM_TURN_DONE_DEG     15.0f   // the turn is done once within this of +/-180...
#define FSM_TURN_DONE_RATE    40.0f   // ...and spinning slower than this (deg/s). In run1 the
                                      // turn ended at ~200 deg/s and Move (35 deg max) couldn't stop it
#define FSM_TURN_TIMEOUT_MS   5000UL
#define FSM_ALIGN_RATIO       1.5f    // move condition: larger IR / smaller IR below this
#define FSM_ALIGN_TIMEOUT_MS  1000UL

enum FsmState {
    FSM_MOVE = 0,
    FSM_APPROACH,
    FSM_TURN,
    FSM_ALIGN
};

// Start in Move holding yaw_deg. Sets the thrust fan; the lift fan is the
// caller's. Call after hovercraft_init(), once the run starts.
void fsm_init(float yaw_deg, uint32_t now_ms);

// Call at a fixed period (SERVO_UPDATE_MS) with fresh IR readings from
// ifr_read() and the integrated yaw from imu_read(). Drives the servo and
// thrust fan. Returns the current state.
FsmState fsm_update(float ir_left_cm, float ir_right_cm, float yaw_deg, uint32_t now_ms);

#endif
