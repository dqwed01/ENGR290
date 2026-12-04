#ifndef FSM_H
#define FSM_H

#include <stdint.h>

/*
 * Hovercraft FSM, drawn in docs/fsm/fsm.plantuml. The FSM sets both fans.
 * The bar check (lift fan off) isn't implemented yet.
 *
 *   Move -> Brake -> Rotate -> Stop -> Move
 *
 * Move:   go straight with steer_update(). Leaves when one side opens up
 *         (the turn condition below); the open side is the turn direction.
 * Brake:  both fans off, servo already at full turn, so the craft lands and
 *         friction kills the leg's speed. Without it (run11) that speed
 *         carried the craft into the top wall halfway through the turn.
 * Rotate: one continuous 180 to the leg's heading +/-180 with
 *         steer_to_heading(). The leg's heading is the corridor's: the
 *         start yaw, then +/-180 per turn, never the yaw at the opening.
 *         The course's U-turn is two 90 deg bends, but stopping at 90
 *         stalled the spin, so it's done in one go.
 * Stop:   both fans off, servo centered, so the craft lands and the next leg
 *         starts from rest. Otherwise the turn launched it down the return
 *         leg faster than it came in.
 *
 * Landing takes ~0.75-0.8 s after the fans cut; getting moving again takes
 * ~1.1-1.2 s after the lift comes back on (run12, run13).
 *
 * Tried and dropped: a split turn (90, cross, 90); an Approach stage that
 * held the heading before turning; an Align stage after the turn (with the
 * fan at the front, its strong corrections pulled the craft into the wall).
 */

// ---- Fans (percent duty) -----------------------------------------------------
// Lift while going straight.
#define FSM_REGULAR_LIFT_PERCENT  80

// Lift during Rotate. Less lift = more skirt friction, so the craft slides
// less while it spins, but too little and it won't rotate.
#define FSM_TURN_LIFT_PERCENT     65

// Thrust while going straight. Lower = slower down the leg and less speed to
// carry into the turn, but a slower run overall.
#define FSM_MOVE_THRUST_PERCENT   60

// Thrust during Rotate. Lower = less sideways shove (the fan is at the
// front, so turning also pushes the craft toward the turn side), but a
// slower spin.
#define FSM_TURN_THRUST_PERCENT   80

// ---- Turn condition (Move -> Brake) ------------------------------------------
// An opening is one of:
//  a) left + right jumps FSM_OPEN_SUM_CM above its running average. Between
//     two walls the sum stays about the same wherever the craft sits (moving
//     toward one wall shortens one reading and lengthens the other); at the
//     opening the open side jumps. Needed because the open side only reaches
//     ~76 cm at the divider tip (it sees the top wall), under STEER_IR_MAX_CM.
//  b) one side past STEER_IR_MAX_CM while the other still reads a wall.
// The longer side is the turn direction.

// How far above the running average the sum must jump. Seen on the course:
// ~42 cm in the corridor, 84-121 cm at the opening (run11-13).
#define FSM_OPEN_SUM_CM       25.0f

// Running-average weight per 20 ms tick: ~1 s time constant.
#define FSM_SUM_ALPHA         0.02f

// Ignore both rules while the yaw is more than this off the leg's heading:
// crooked, one IR looks down the corridor and reads long (run1: false turn
// 38 deg off; run5: 125 deg off). On the floor's slope the craft leans up to
// ~22 deg into it while staying centered (run23: 22.5 at the opening, which
// only fired once the yaw dropped back to 19.7 under the old 20).
#define FSM_OPEN_MAX_OFF_DEG  30.0f

// The opening must be seen this long in a row (2 ticks), to ignore noise.
#define FSM_CONFIRM_MS        40UL

// No turn until both IRs have read a close wall (STEER_IR_CLOSE_CM, 50 cm)
// for this long on the current leg. After a 180 the craft starts in the open
// past the divider tip, where one side reads long or open. run12: a second
// turn right after Stop. run16: the right IR read 85 cm past the tip, which
// used to count as a wall, then went over 85 -> a false turn.
#define FSM_MOVE_MIN_MS       1500UL

// ---- Turn ---------------------------------------------------------------------
// Brake: fans off this long before rotating. Must cover the ~0.75-0.8 s it
// takes to land: 800 landed (run12), 400 still hovered and slid into the
// divider tip mid-turn (run13). Too long only adds time on the ground.
// 500 set by hand on the craft.
#define FSM_BRAKE_MS          500UL

// ---- When the 180 ends (Rotate -> Stop) ---------------------------------------
// Every tick of Rotate checks three ways to end the turn. The first one
// that's true cuts the fans and goes to Stop.

// 1) Cut early. The craft keeps spinning for a moment after the fans cut,
//    so cut them this many deg before 180 and let the leftover spin finish
//    it. Also cuts at once if it's already past 180.
//    run12: cut 8 deg before, landed ~10 past.
//    Ends past 180: raise it. Ends short: lower it.
#define FSM_STOP_LEAD_DEG     10.0f

// 2) Already there: within FSM_TURN_DONE_DEG of 180 AND spinning slower than
//    FSM_TURN_DONE_RATE. Catches a turn that creeps in too slowly for rule 1.
//    The speed check keeps it from ending the turn while still whipping past
//    180 (run1 did, at ~200 deg/s, and Move's gentle steering couldn't stop
//    the spin).
//    Example (run13): 13 deg left at ~30 deg/s -> done, landed 3 short.
#define FSM_TURN_DONE_DEG     15.0f   // close enough to 180 (deg)
#define FSM_TURN_DONE_RATE    40.0f   // slow enough (deg/s)

// 3) Give up after this long, counted from the start of Rotate, so it can't
//    spin in place forever. run12 took 4.5 s.
#define FSM_TURN_TIMEOUT_MS   5000UL

// Stop: fans off this long after the 180 so the craft lands and the next leg
// starts from rest. Too short and the turn launches the craft down the
// next leg. 400 set by hand on the craft.
#define FSM_STOP_MS           400UL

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
