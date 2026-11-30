#ifndef FSM_H
#define FSM_H

#include <stdint.h>

/*
 * Hovercraft FSM from docs/fsm/fsm.plantuml: Move <-> Turn. The bar check
 * (lift fan off) isn't implemented yet, and the lift fan stays at the duty
 * main.ino sets.
 *
 * Move: go straight with steer_update(). Turn condition: one IR reading
 *   >> the other for FSM_CONFIRM_MS. The open side is the turn direction.
 * Turn: the course's U-turn is two 90 deg bends back to back. One continuous
 *   180 (the first version) spun almost in place: in run1 (2nd) it stopped
 *   at 180 within 2 deg, but on top of the divider tip instead of in the
 *   return channel. So Turn crosses over between the bends:
 *   APPROACH  hold the heading for FSM_TURN_DELAY_MS so the craft is into
 *             the opening before it turns
 *   TURN_1    rotate to entry heading +/-90
 *   CROSS     hold +/-90 for FSM_CROSS_MS: slide across the top to the
 *             return channel
 *   TURN_2    rotate to entry heading +/-180
 *   ALIGN     move condition: yaw ~ 180 turned (TURN_2 done) and IRx ~ IRy
 * Every Turn stage has a timeout that moves on to the next stage, so a
 * missed reading can't leave the craft spinning in place.
 */

// ---- Thrust ---------------------------------------------------------------
#define FSM_MOVE_THRUST_PERCENT  45   // run3 at 60: reached the top too fast, hit the top wall
                                      // during the turn and wedged in the corner
#define FSM_TURN_THRUST_PERCENT  60   // lower = slower into the bend, but less turning force

// ---- Turn condition (Move -> Turn) ---------------------------------------
#define FSM_TURN_RATIO        2.0f    // open side reads >= this x the other side...
                                      // ...or past STEER_IR_MAX_CM while the other is valid
#define FSM_RATIO_MIN_WALL_CM 15.0f   // ratio rule ignored when the near wall is closer than this
#define FSM_RATIO_MAX_OFF_DEG 20.0f   // ...or when yaw is more than this off the leg's heading. Crooked,
                                      // one IR reads long: run1 (2nd) fired a false turn at 46 vs 20 cm, 38 deg off
#define FSM_CONFIRM_MS        100UL   // condition must hold this long (filters noise)
#define FSM_MOVE_MIN_MS       1500UL  // no new turn this soon after starting or finishing one
#define FSM_TURN_DELAY_MS     10UL   // keep going straight this long into the opening before turning

// ---- Turn stages ------------------------------------------------------------
#define FSM_TURN_DONE_DEG     15.0f   // a half turn is done once within this of +/-90 or +/-180...
#define FSM_TURN_DONE_RATE    40.0f   // ...and, for TURN_2 only, spinning slower than this (deg/s). In
                                      // run1 the turn ended at ~200 deg/s and Move (35 deg max) couldn't stop it.
                                      // TURN_1 doesn't wait to slow down: CROSS holds +/-90 and damps it
#define FSM_TURN_TIMEOUT_MS   5000UL  // per half turn
#define FSM_CROSS_MS          300UL   // starting guess. Ends on the divider tip again: raise.
                                      // Hits the far wall before turning down: lower
#define FSM_ALIGN_RATIO       1.5f    // move condition: larger IR / smaller IR below this
#define FSM_ALIGN_TIMEOUT_MS  1000UL

enum FsmState {
    FSM_MOVE = 0,
    FSM_APPROACH,
    FSM_TURN_1,
    FSM_CROSS,
    FSM_TURN_2,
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
