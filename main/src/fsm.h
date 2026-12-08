#ifndef FSM_H
#define FSM_H

#include <stdint.h>

/*
 * Hovercraft state machine (diagram: docs/fsm/fsm.plantuml). Sets both fans
 * and the servo.
 *
 *   Move -> Brake -> Rotate -> Stop -> Move
 *   Move -> Under bar -> Move                (ultrasonic sees the bar, once)
 *           Brake -> Advance -> Brake        (short of the top, uphill, once)
 *                              Stop -> Cross -> Move  (turn ended short)
 *
 * Move:      go straight with steer_update() until one side opens up; the
 *            open side is the turn direction. A sudden backward jolt (a bar
 *            on the floor) maxes the lift and thrust for FSM_BAR_LIFT_MS.
 * Under bar: the ultrasonic reads the overhead bar: both fans off, servo
 *            centered, for FSM_UNDER_BAR_MS, then back to Move.
 * Brake:     both fans off with the servo already at full turn, so the craft
 *            lands and friction removes the leg's forward speed.
 * Advance:   end of an uphill leg only, if the first Brake landed short of
 *            the top wall: fans on, servo centered, go straight until the
 *            outer IR reads under FSM_ADVANCE_CM, then Brake again.
 * Rotate:    one continuous 180 to the leg's heading +/-180 with
 *            steer_to_heading(). The leg's heading is the corridor's (start
 *            yaw, then +/-180 per turn), not the yaw at the opening.
 * Stop:      both fans off, servo centered, so the next leg starts from rest.
 * Cross:     the turn ended short of the return corridor: drive at
 *            FSM_CROSS_ANGLE_DEG toward the outer wall until the outer IR
 *            reads FSM_CROSS_DONE_CM, then turn back to the leg's heading.
 *
 * The floor slopes along the course, so the legs alternate downhill and
 * uphill and each direction has its own fan settings.
 */

// ---- Fans (percent duty) ------------------------------------------------------
// Less lift = more skirt friction = slower.
#define FSM_LIFT_WITH_SLOPE_PERCENT       75   // downhill legs
#define FSM_LIFT_AGAINST_SLOPE_PERCENT    90   // uphill legs
#define FSM_THRUST_WITH_SLOPE_PERCENT     25   // downhill legs
#define FSM_THRUST_AGAINST_SLOPE_PERCENT  60   // uphill legs

// 1 if the first leg goes downhill, 0 if uphill. Flips on every 180.
#define FSM_FIRST_LEG_WITH_SLOPE   0

// Rotate after an uphill leg
#define FSM_TURN_LIFT_PERCENT     75
#define FSM_TURN_THRUST_PERCENT   70

// Rotate after a downhill leg: less lift so the craft slides less while it
// spins at the bottom of the slope
#define FSM_TURN_AFTER_DOWNHILL_LIFT_PERCENT    68
#define FSM_TURN_AFTER_DOWNHILL_THRUST_PERCENT  70

// ---- Floor bar (Move) ---------------------------------------------------------
// A forward acceleration of -FSM_BAR_JOLT_G or less means the craft hit a bar
// on the floor: both fans go to max for FSM_BAR_LIFT_MS so the skirt rides
// up and the craft pushes over it.
#define FSM_BAR_JOLT_G          0.40f
#define FSM_BAR_LIFT_PERCENT    100
#define FSM_BAR_THRUST_PERCENT  100
#define FSM_BAR_LIFT_MS         2000UL

// ---- Under the bar (Move -> Under bar -> Move) ---------------------------------
// FSM_UNDER_BAR_READINGS ultrasonic readings in a row at or under
// US_BAR_HEIGHT (ultrasonic.h) mean the craft is under the bar. Two readings
// (~60 ms apart) so one bad echo can't stop the craft. Once per run.
#define FSM_UNDER_BAR_MS        2000UL
#define FSM_UNDER_BAR_READINGS  2

// ---- Turn condition (Move -> Brake) -------------------------------------------
// An opening is either:
//  a) left + right rises FSM_OPEN_SUM_CM above its running average. Between
//     two walls the sum stays about the same wherever the craft sits; at the
//     opening the open side jumps. The open side only reaches ~76 cm (it sees
//     the top wall), so rule b) alone would miss it.
//  b) one side past STEER_IR_MAX_CM while the other still reads a wall.
// For a) the turn goes toward the side that rose more above its own average.
// An opening on the same side as the last turn is ignored: turns alternate.
#define FSM_OPEN_SUM_CM       15.0f
#define FSM_SUM_ALPHA         0.02f    // running average per 20 ms tick: ~1 s time constant

// Ignore openings while the yaw is more than this off the leg's heading:
// crooked, one IR looks down the corridor and reads long.
#define FSM_OPEN_MAX_OFF_DEG  30.0f

// A condition must hold this long (2 ticks) to count.
#define FSM_CONFIRM_MS        40UL

// No turn until both IRs have read a close wall for this long on the current
// leg. After a 180 the craft starts past the divider tip, where one side
// reads open.
#define FSM_MOVE_MIN_MS       1500UL

// ---- Turn ---------------------------------------------------------------------
// Brake: fans off this long so the craft lands (~0.75 s) before rotating.
#define FSM_BRAKE_MS          500UL

// Advance: after an uphill leg's first Brake, an outer IR reading over this
// means the craft stopped short of the top wall.
#define FSM_ADVANCE_CM             20.0f
#define FSM_ADVANCE_THRUST_PERCENT 50
#define FSM_ADVANCE_TIMEOUT_MS     3000UL

// Rotate ends on the first of:
//  1) within FSM_STOP_LEAD_DEG of 180: the craft keeps spinning after the
//     fans cut, and the leftover spin finishes the turn.
//  2) within FSM_TURN_DONE_DEG of 180 and turning slower than
//     FSM_TURN_DONE_RATE: catches a turn that creeps in slowly.
//  3) FSM_TURN_TIMEOUT_MS, so it can't spin in place forever.
#define FSM_STOP_LEAD_DEG     10.0f
#define FSM_TURN_DONE_DEG     15.0f    // deg
#define FSM_TURN_DONE_RATE    40.0f    // deg/s
#define FSM_TURN_TIMEOUT_MS   5000UL

// Stop: fans off this long after the 180 so the craft lands.
#define FSM_STOP_MS           400UL

// ---- Cross (turn ended short of the return corridor) ---------------------------
// The outer IR (the side away from the turn) is 55 deg off the nose, so at
// FSM_CROSS_CHECK_DEG into the turn it points almost square at the return
// corridor's outer wall. Rotate checks it once there:
//  - over FSM_CROSS_CHECK_CM: the craft is short. Stop, then Cross.
//  - under FSM_EARLY_STOP_CM: already close to the outer wall. Stop now,
//    before the front thrust fan pushes the craft into it.
#define FSM_CROSS_CHECK_DEG   135.0f
#define FSM_CROSS_CHECK_CM    48.0f
#define FSM_EARLY_STOP_CM     50.0f

// Cross drives at this angle off the new leg toward the outer wall, then
// turns back once the outer IR reads FSM_CROSS_DONE_CM or less.
#define FSM_CROSS_ANGLE_DEG   60.0f
#define FSM_CROSS_DONE_CM     45.0f
#define FSM_CROSS_TIMEOUT_MS  5000UL

enum FsmState {
    FSM_MOVE = 0,
    FSM_BRAKE,
    FSM_TURN,
    FSM_STOP,
    FSM_CROSS,
    FSM_ADVANCE,
    FSM_UNDER_BAR
};

// Start in Move, holding yaw_deg as the first leg's heading.
void fsm_init(float yaw_deg, uint32_t now_ms);

// Call every control tick with fresh IR readings (ifr_read()), the newest
// ultrasonic reading or US_NO_READING if there isn't a new one, and the
// integrated yaw (imu_read()). Returns the current state.
FsmState fsm_update(float ir_left_cm, float ir_right_cm, float us_cm, float yaw_deg, uint32_t now_ms);

#endif
