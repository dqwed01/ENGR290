#ifndef FSM_H
#define FSM_H

#include <stdint.h>

/*
 * Hovercraft FSM, drawn in docs/fsm/fsm.plantuml. The FSM sets both fans.
 *
 *   Move -> Brake -> Rotate -> Stop -> Move
 *   any state -> Under bar -> same state            (ultrasonic sees the bar, once)
 *           Brake -> Advance -> Brake               (short of the top, uphill, once)
 *                              Stop -> Cross -> Move  (turn ended short)
 *
 * Move:   go straight with steer_update(). Leaves when one side opens up
 *         (the turn condition below); the open side is the turn direction.
 *         A sudden stop (a bar on the floor) maxes the lift and thrust for
 *         2 s (FSM_BAR_BOOST).
 * Under bar: the ultrasonic reads the bar (US_BAR_HEIGHT): both fans off,
 *         servo left where it was, so the craft lands under it for FSM_UNDER_BAR_MS,
 *         then back to the state it interrupted, with that state's fans.
 *         Once per run, in any state. Rotate and Cross carry on from where
 *         they were; the other states start their timers over.
 * Brake:  both fans off, servo already at full turn, so the craft lands and
 *         friction kills the leg's speed. Without it (run11) that speed
 *         carried the craft into the top wall halfway through the turn.
 * Advance: only at the end of an uphill leg (FSM_FIRST_LEG_WITH_SLOPE), and
 *         only when the first Brake landed with the outer IR (the side
 *         away from the turn) over FSM_ADVANCE_CM: fans back on, servo
 *         centered (no steering), straight ahead until it reads under that, then
 *         Brake again and Rotate. At most once per turn.
 * Rotate: one continuous 180 to the leg's heading +/-180 with
 *         steer_to_heading(). The leg's heading is the corridor's: the
 *         start yaw, then +/-180 per turn, never the yaw at the opening.
 *         The course's U-turn is two 90 deg bends, but stopping at 90
 *         stalled the spin, so it's done in one go. It stops early, at
 *         FSM_CROSS_CHECK_DEG, when the outer IR says the craft is already
 *         close to the outer wall (FSM_EARLY_STOP_CM): the fan would push it
 *         on into the wall.
 * Stop:   both fans off, servo centered, so the craft lands and the next leg
 *         starts from rest. Otherwise the turn launched it down the return
 *         leg faster than it came in.
 * Cross:  only when Rotate found the craft short of the return corridor
 *         (see FSM_CROSS_CHECK_CM): Rotate stops at FSM_CROSS_CHECK_DEG,
 *         and Cross turns the nose FSM_CROSS_ANGLE_DEG off the new leg
 *         toward the outer wall and drives that way until the outer IR
 *         (about square to the wall) says the craft is far enough over. It
 *         then turns back to within STEER_IR_MAX_OFF_DEG of the leg's
 *         heading with the full turn deflection, and Move takes over.
 *         The floor slopes partway down the straight and pushes the craft
 *         right: right turns end ~40 cm from the outer wall, left turns
 *         52-72 cm, over the divider tip line (run19-22).
 *
 * Landing takes ~0.75-0.8 s after the fans cut; getting moving again takes
 * ~1.1-1.2 s after the lift comes back on (run12, run13).
 *
 * Tried and dropped: a split turn (90, cross, 90); an Approach stage that
 * held the heading before turning; an Align stage after the turn (with the
 * fan at the front, its strong corrections pulled the craft into the wall).
 */

// ---- Fans (percent duty) -----------------------------------------------------
// Lift while going straight. Used by TRIM_TEST (main.ino) and as the base
// for the two per-direction values below.
#define FSM_REGULAR_LIFT_PERCENT  70

// The floor isn't level, so the craft goes faster down one leg than the
// other. Every turn is a 180, so the legs alternate: with the slope, against
// it, with it... Each leg gets its own lift (Move, plus Advance and Cross,
// which run on the same legs). Less lift = more skirt friction = slower.
// Too slow going against the slope: raise FSM_LIFT_AGAINST_SLOPE_PERCENT.
// Too fast going with it: lower FSM_LIFT_WITH_SLOPE_PERCENT.
// Set both to FSM_REGULAR_LIFT_PERCENT to go back to one lift for every leg.
#define FSM_LIFT_WITH_SLOPE_PERCENT     75   // downhill legs
#define FSM_LIFT_AGAINST_SLOPE_PERCENT  90   // uphill legs

// 1 if the first leg (from the start position) goes with the slope
// (downhill, the faster one), 0 if it goes against it. Flips on every 180.
#define FSM_FIRST_LEG_WITH_SLOPE   0   // the run always starts uphill

// Lift during Rotate after an uphill leg (after a downhill leg:
// FSM_TURN_AFTER_DOWNHILL_LIFT_PERCENT below). Less lift = more skirt
// friction, so the craft slides less while it spins, but too little and it
// won't rotate.
#define FSM_TURN_LIFT_PERCENT     75

// Thrust while going straight. Lower = slower down the leg and less speed to
// carry into the turn, but a slower run overall.
#define FSM_MOVE_THRUST_PERCENT   50

// Thrust per leg, like the lift above: lower going with the slope (downhill)
// so the craft doesn't build up as much speed, higher going against it.
// Used in Move and Cross; flips on every 180 with the lift, set by
// FSM_FIRST_LEG_WITH_SLOPE. Set both to FSM_MOVE_THRUST_PERCENT for one
// thrust on every leg. (Advance keeps FSM_ADVANCE_THRUST_PERCENT.)
#define FSM_THRUST_WITH_SLOPE_PERCENT     18   // downhill legs
#define FSM_THRUST_AGAINST_SLOPE_PERCENT  58   // uphill legs

// Thrust during Rotate after an uphill leg (after a downhill leg:
// FSM_TURN_AFTER_DOWNHILL_THRUST_PERCENT below). Lower = less sideways shove
// (the fan is at the front, so turning also pushes the craft toward the turn
// side), but a slower spin.
#define FSM_TURN_THRUST_PERCENT   70

// Rotate's lift and thrust for the turn right after a downhill leg, i.e. the
// 180 at the bottom of the slope. Same meaning as the two above, which the
// turn after an uphill leg keeps.
// Slides into the back wall or the divider tip while spinning: lower the lift.
// Spins too slowly or stalls: raise the thrust.
// Lift: lower than the uphill turn's 75, set by hand on the craft.
#define FSM_TURN_AFTER_DOWNHILL_LIFT_PERCENT    68
#define FSM_TURN_AFTER_DOWNHILL_THRUST_PERCENT  70

// ---- Floor bar (Move) ---------------------------------------------------------
// A bar on the floor stops the craft dead on a straight. When the forward
// accelerometer jolts backward by FSM_BAR_JOLT_G or more in Move, the lift
// goes to FSM_BAR_LIFT_PERCENT and the thrust to FSM_BAR_THRUST_PERCENT for
// FSM_BAR_LIFT_MS so the skirt rides up and the craft pushes over the bar,
// then both go back to the leg's own. Steering carries on.
// Leaving Move (a turn) ends it. Comment out to turn it off.
#define FSM_BAR_BOOST

// A guess: no log has ax yet. Record a run with IMU_STREAM and set it
// between the ax seen while moving normally and a bar hit's dip.
// Misses the bar: lower it. Boosts without a bar (e.g. brushing a wall):
// raise it.
#define FSM_BAR_JOLT_G        0.40f
#define FSM_BAR_LIFT_PERCENT  100
#define FSM_BAR_THRUST_PERCENT 100
#define FSM_BAR_LIFT_MS       2000UL   // how long both stay up

// ---- Under the bar (ultrasonic, any state -> Under bar -> same state) ----------
// In any state, FSM_UNDER_BAR_READINGS new ultrasonic readings in a row at or
// under US_BAR_HEIGHT (ultrasonic.h) mean the bar: both fans off, servo
// left where it was, for FSM_UNDER_BAR_MS, then back to the interrupted state.
// A failed read (US_NO_READING) neither counts nor breaks the run of
// readings; anything over US_BAR_HEIGHT (including US_OUT_OF_RANGE) does.
// Once per run, in any state: the bar can sit where the craft turns.
#define FSM_UNDER_BAR_MS        3500UL   // Minh-Tri's value
#define FSM_UNDER_BAR_READINGS  2        // ~60 ms apart: one bad echo can't stop the craft

// ---- Turn condition (Move -> Brake) ------------------------------------------
// An opening is one of:
//  a) left + right jumps FSM_OPEN_SUM_CM above its running average. Between
//     two walls the sum stays about the same wherever the craft sits (moving
//     toward one wall shortens one reading and lengthens the other); at the
//     opening the open side jumps. Needed because the open side only reaches
//     ~76 cm at the divider tip (it sees the top wall), under STEER_IR_MAX_CM.
//  b) one side past STEER_IR_MAX_CM while the other still reads a wall.
// The turn direction: for b) the side past STEER_IR_MAX_CM, for a) the side
// that rose more above its own running average. Not simply the longer side:
// off center (e.g. against the left wall: L ~10, R ~45) the side that opened
// can still read shorter than the other one.

// Turns alternate: after a right turn only a left one, and the other way
// round (the first turn can go either way). An opening on the same side as
// the last turn is ignored. That also blocks the false turns seen right
// after a 180, when the inner IR looks past the divider tip (run12, run16).
// Comment out to allow any turn.
#define FSM_ALTERNATE_TURNS

// How far above the running average the sum must jump. Seen on the course:
// ~42 cm in the corridor, 84-121 cm at the opening (run11-13).
// run30 (sum 36-42 in the corridor): +25 fired at 6.48 s and the craft slid
// into the top wall; +15 would have fired at 6.24 s.
#define FSM_OPEN_SUM_CM       15.0f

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

// Advance on/off. Off: Brake always goes straight to Rotate. Comment out to
// turn Advance off (the settings below are only used when it's on).
#define FSM_USE_ADVANCE

// Advance: after the first Brake at the end of an uphill leg, an outer IR
// reading over this means the craft stopped short of where it should turn:
// go straight until it reads under it, then Brake again. Never after a
// downhill leg: that one arrives fast and overshoots, not short. A reading
// past STEER_IR_MAX_CM counts as over, a failed read (-1) doesn't.
// For scale (run30, left turn): the outer (right) IR read 16-17 cm the whole
// way up the corridor and at the Brake, so it wouldn't have advanced.
// Advances when it shouldn't: raise. Turns too early: lower.
#define FSM_ADVANCE_CM        20.0f

// Thrust while advancing. The craft starts from rest and lands again
// right after, so lower = less slide after the second Brake.
#define FSM_ADVANCE_THRUST_PERCENT 50

// Give up on Advance after this long and Brake anyway. Covers the ~1.1-1.2 s
// of lift spin-up from rest plus the move.
#define FSM_ADVANCE_TIMEOUT_MS 3000UL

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

// ---- Cross (turn ended short of the return corridor) -------------------------
// The outer IR (the side away from the turn) is 55 deg off the nose, so
// ~35 deg before the end of the 180 it points straight at the return
// corridor's outer wall and reads the craft's real distance from it.

// How far into the turn Rotate checks the outer IR once, and stops there if
// the craft is short. At 135 the IR is 10 deg short of square to the wall.
// Earlier it starts to see the top wall instead (run24 at 110-125: 35-50 cm
// off the top wall, which would pass as "not short"). The leftover spin
// after the cut carries on ~20-30 deg (run23: 155 -> 186, run24: 136 -> 158).
#define FSM_CROSS_CHECK_DEG   135.0f

// The angle Cross drives at, off the new leg toward the outer wall. Steeper
// moves the craft over in less distance down the course: the turn leaves it
// right above the divider tip. 35 needed ~36 cm down the course for ~25 cm
// over and ran into the tip (run24: inner IR 8-12 cm for 1 s while it
// scraped past); 60 needs ~14 cm. At 60 the outer IR is 25 deg past square
// to the wall, so it reads ~10% long (35 -> ~32 cm away).
// Still clips the tip: raise. Over 70 the IR starts losing the wall.
#define FSM_CROSS_ANGLE_DEG   60.0f

// At the check, an outer IR reading over this means the craft is short.
// Seen at 135-150 deg into the turn: right turns (cleared) 33-41 cm, left
// turns (over the tip line) 52-72 cm (run12-14, run19-22). A reading past
// STEER_IR_MAX_CM counts as short too. A failed read (-1) doesn't.
// Example (run22): R 72 at 135 deg -> short -> Stop now, then Cross.
#define FSM_CROSS_CHECK_CM    48.0f

// At the same check, an outer IR reading under this means the craft is
// already close to the outer wall: Rotate stops right there (no Cross).
// The thrust fan is at the front, so every degree of Rotate with the fans
// on pushes the craft further toward that wall; turns that went on to 180
// ended against it, mostly right turns. The leftover spin (~20-30 deg)
// and Move's heading hold finish the 180.
// A guess: no log of the official course yet. For scale, centered in a
// 60 cm corridor the outer IR reads ~20 cm square to the wall.
// Still ends against the outer wall: raise. Ends short (Cross after it,
// or far from the outer wall): lower.
// An IR pressed against the wall (under ~10 cm) reads long, so this can't
// see a craft already touching it.
#define FSM_EARLY_STOP_CM     50.0f

// Cross stops crossing and turns back once the outer IR reads this or less
// (for FSM_CONFIRM_MS). The craft keeps sliding toward the outer wall while
// it turns back, so stop early: run26 had cleared the tip by R 46 (inner IR
// open), and ending at 35 put the nose into the outer wall 0.6 s later.
// Example (run26): R 73 at the check -> crosses until R 45 -> turns back.
// Hits the outer wall: raise. Clips the tip while turning back: lower.
#define FSM_CROSS_DONE_CM     45.0f

// Give up on Cross after this long and go to Move anyway. Covers ~1.1-1.2 s
// of lift spin-up from rest, the crossing and the turn back. run27 took
// 3.45 s in all (~1 s of it spin-up), too close to the old 4000.
#define FSM_CROSS_TIMEOUT_MS  5000UL

// Stop: fans off this long after the 180 so the craft lands and the next leg
// starts from rest. Too short and the turn launches the craft down the
// next leg. 400 set by hand on the craft.
#define FSM_STOP_MS           400UL

enum FsmState {
    FSM_MOVE = 0,
    FSM_BRAKE,
    FSM_TURN,
    FSM_STOP,
    FSM_CROSS,
    FSM_ADVANCE,
    FSM_UNDER_BAR
};

// Start in Move holding yaw_deg. Sets both fans. Call after
// hovercraft_init(), once the run starts.
void fsm_init(float yaw_deg, uint32_t now_ms);

// Call at a fixed period (SERVO_UPDATE_MS) with fresh IR readings from
// ifr_read() and the integrated yaw from imu_read(). us_cm: a new
// ultrasonic reading from us_read() this tick, or US_NO_READING when there
// isn't one (it's read less often than the FSM runs). Drives the servo and
// both fans. Returns the current state.
FsmState fsm_update(float ir_left_cm, float ir_right_cm, float us_cm, float yaw_deg, uint32_t now_ms);

#endif
 