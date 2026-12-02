#ifndef FSM_H
#define FSM_H

#include <stdint.h>

/*
 * Hovercraft FSM from docs/fsm/fsm.plantuml: Move <-> Turn. The bar check
 * (lift fan off) isn't implemented yet. The FSM sets both fans.
 *
 * Move: go straight with steer_update(). Turn condition: an opening on one
 *   side (see FSM_OPEN_SUM_CM) for FSM_CONFIRM_MS. The open side is the
 *   turn direction.
 * Turn: the course's U-turn is two 90 deg bends back to back, done as one
 *   continuous rotation. A split version (rotate to 90, hold it to slide
 *   across, rotate to 180) was tried after run1 (2nd) and dropped: turning
 *   to 90 eased the fan back ~50 deg early and stalled the spin. The turn
 *   starts on the tick the opening is confirmed (an earlier Approach stage
 *   that held the heading first was dropped).
 *   Brake: both fans off for FSM_BRAKE_MS, servo already at the turn's
 *   deflection, so the craft lands and stops at the opening. In run11 the
 *   leg's forward speed carried it into the top wall ~90 deg into the turn.
 *   Rotate straight to entry heading +/-180. The servo stays at full
 *   deflection until the yaw-rate damping eases it off approaching 180.
 *   Once it will coast the rest of the way (FSM_STOP_COAST_S), or within
 *   FSM_TURN_DONE_DEG and slower than FSM_TURN_DONE_RATE (or after FSM_TURN_TIMEOUT_MS, so it
 *   can't spin in place forever) it cuts both fans for FSM_STOP_MS (Stop):
 *   the craft lands and friction stops it, so the next leg starts from rest
 *   like the first one. The turn used to launch it down the return leg
 *   faster than it came in. Then Move. An Align stage in between held the
 *   heading with the turn's steering (75 deg, strong damping); with the fan
 *   at the front each correction pulled the craft into the new left wall.
 *   Move's gentler steering takes over instead, and its IR balance pushes
 *   off the near wall.
 */

// ---- Lift fan ---------------------------------------------------------------
#define FSM_REGULAR_LIFT_PERCENT  80  // Move
#define FSM_TURN_LIFT_PERCENT     65  // during the turn. Reduce lift to slow down

// ---- Thrust ---------------------------------------------------------------
#define FSM_MOVE_THRUST_PERCENT  60   // lower = slower into the turn: less upward drift into the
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
#define FSM_MOVE_MIN_MS       1500UL  // no turn until both IRs have been in range this long in
                                      // the current leg (after a 180 the craft starts in the open)

// ---- Turn stages ------------------------------------------------------------
#define FSM_BRAKE_MS          750UL   // lift and thrust off at the opening, before rotating.
                                      // Landing takes ~0.75-0.8 s: 400 still hovered (run13)
#define FSM_TURN_DONE_DEG     15.0f   // the turn is done once within this of +/-180...
#define FSM_TURN_DONE_RATE    40.0f   // ...and spinning slower than this (deg/s). In run1 the
                                      // turn ended at ~200 deg/s and Move (35 deg max) couldn't stop it
#define FSM_TURN_TIMEOUT_MS   5000UL
#define FSM_STOP_MS           750UL  // lift and thrust off after the 180, long enough for the
                                      // lift fan to spin down and the craft to stop
#define FSM_STOP_COAST_S      1.0f    // how long it keeps turning after the fans cut: Stop starts
                                      // once the angle left <= rate x this. Cutting at <= 40 deg/s
                                      // landed ~20 deg past 180. Still past: raise. Short: lower
#define FSM_STOP_MAX_LEAD_DEG 10.0f   // ...but never more than this before 180 (mid-turn it spins
                                      // at 150-250 deg/s, which would cut the fans ~90 deg early)

enum FsmState {
    FSM_MOVE = 0,
    FSM_BRAKE,
    FSM_TURN,
    FSM_STOP
};

// Start in Move holding yaw_deg. Sets both fans. Call after
// hovercraft_init(), once the run starts.
void fsm_init(float yaw_deg, uint32_t now_ms);

// Call at a fixed period (SERVO_UPDATE_MS) with fresh IR readings from
// ifr_read() and the integrated yaw from imu_read(). Drives the servo and
// thrust fan. Returns the current state.
FsmState fsm_update(float ir_left_cm, float ir_right_cm, float yaw_deg, uint32_t now_ms);

#endif
