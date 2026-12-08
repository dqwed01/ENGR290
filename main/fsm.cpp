#include <avr/io.h>
#include <math.h>
#include <stdio.h>

#include "src/fsm.h"
#include "src/steering.h"
#include "src/servo.h"
#include "src/pwm.h"
#include "src/global.h"
#include "src/uart.h"
#include "src/imu.h"
#include "src/ultrasonic.h"

static FsmState state = FSM_MOVE;
static uint32_t state_start_ms = 0;
static uint32_t cond_since_ms = 0;  // when the exit condition became true, 0 = not true
static float turn_target = 0;       // in Move: this leg's heading; from the turn on: the next leg's
static int8_t turn_dir = 0;         // +1 = left (CCW), -1 = right
static float ir_sum_avg = 0;        // running average of left + right in Move, 0 = none yet
static float ir_left_avg = 0;       // ...and of each side alone, to see which one opened
static float ir_right_avg = 0;
static uint32_t walls_since_ms = 0; // when both IRs first saw a wall this leg, 0 = not yet
static bool cross_checked = false;  // Rotate has looked at the outer IR this turn
static bool cross = false;          // the turn ended short: Cross after Stop
static float cross_heading = 0;     // Cross: FSM_CROSS_ANGLE_DEG short of the 180
static bool cross_back = false;     // Cross: far enough over, turning back to the leg
static bool advanced = false;       // this turn has already been through Advance
static bool with_slope = FSM_FIRST_LEG_WITH_SLOPE;  // turn_target's leg goes downhill
static uint32_t bar_boost_ms = 0;   // FSM_BAR_BOOST: when the lift went to max, 0 = not boosting
static uint8_t under_bar_count = 0; // ultrasonic readings in a row at the bar
static bool under_bar_done = false; // the run has been under the bar (once per run)
static FsmState bar_resume = FSM_MOVE; // Under bar: the state to go back to

static void set_thrust(uint8_t percent){
    pwm_set_duty(&OCR0B, 255, percent);  // thrust fan
}

static void set_lift(uint8_t percent){
    pwm_set_duty(&OCR0A, 255, percent);  // lift fan
}

// Lift for the leg the craft is on now (turn_target's leg): see
// FSM_LIFT_WITH_SLOPE_PERCENT in fsm.h
static uint8_t leg_lift(){
    return with_slope ? FSM_LIFT_WITH_SLOPE_PERCENT : FSM_LIFT_AGAINST_SLOPE_PERCENT;
}

// Thrust for the leg the craft is on now, like leg_lift()
static uint8_t leg_thrust(){
    return with_slope ? FSM_THRUST_WITH_SLOPE_PERCENT : FSM_THRUST_AGAINST_SLOPE_PERCENT;
}

// Between the opening and the end of the 180 (Brake, Advance, Rotate): true
// if the leg that's ending went uphill. with_slope already flipped to the
// next leg at the opening, so the next leg going downhill means this one
// went uphill
static bool ending_leg_uphill(){
    return with_slope;
}

// FSM_BAR_BOOST (fsm.h): in Move, a backward jolt maxes the lift and thrust
// for a while
static void bar_boost(uint32_t now_ms){
    #ifdef FSM_BAR_BOOST
    float ax_min = imu_take_ax_min_g();  // every tick, so each look is fresh
    if (bar_boost_ms != 0) {
        if ((uint32_t)(now_ms - bar_boost_ms) >= FSM_BAR_LIFT_MS) {
            bar_boost_ms = 0;
            set_lift(leg_lift());
            set_thrust(leg_thrust());
        }
        return;
    }
    if (ax_min <= -FSM_BAR_JOLT_G) {
        bar_boost_ms = now_ms ? now_ms : 1;
        set_lift(FSM_BAR_LIFT_PERCENT);
        set_thrust(FSM_BAR_THRUST_PERCENT);
    }
    #else
    (void)now_ms;
    #endif
}

// Under bar (fsm.h): true once FSM_UNDER_BAR_READINGS new readings in a row
// are at or under US_BAR_HEIGHT. US_NO_READING is no news: keep the count
static bool under_bar_seen(float us_cm){
    if (under_bar_done || us_cm == US_NO_READING) return false;
    if (us_cm > US_BAR_HEIGHT) {
        under_bar_count = 0;
        return false;
    }
    if (under_bar_count < 255) under_bar_count++;
    return under_bar_count >= FSM_UNDER_BAR_READINGS;
}

static bool ir_valid(float cm){
    return cm >= STEER_IR_MIN_CM && cm <= STEER_IR_MAX_CM;
}

// The wall beside the craft (STEER_IR_CLOSE_CM). Longer readings look past
// the divider tip or into an opening. Any successful reading counts, even
// under STEER_IR_MIN_CM: that short, the craft is against the wall. Without
// it, hugging a wall kept the turn check from ever starting (only -1 is a
// failed read)
static bool ir_close(float cm){
    return cm >= 0 && cm <= STEER_IR_CLOSE_CM;
}

// Learns what left + right reads between two walls. Only learns with both
// walls close: right after a 180 one IR looks past the divider tip (run16:
// 40 + 85 = 125 cm), and that first reading would set the average far too
// high. Readings far from the average either way (an opening, or pressed
// against a wall) are left out, so they can't drag it
static void track_ir_sum(float left_cm, float right_cm){
    if (!ir_close(left_cm) || !ir_close(right_cm)) return;
    float sum = left_cm + right_cm;
    if (ir_sum_avg <= 0) {
        ir_sum_avg = sum;
        ir_left_avg = left_cm;
        ir_right_avg = right_cm;
    } else if (fabsf(sum - ir_sum_avg) < FSM_OPEN_SUM_CM) {
        ir_sum_avg += FSM_SUM_ALPHA * (sum - ir_sum_avg);
        ir_left_avg += FSM_SUM_ALPHA * (left_cm - ir_left_avg);
        ir_right_avg += FSM_SUM_ALPHA * (right_cm - ir_right_avg);
    }
}

// The FSM's "IRx_cm >> IRy_cm": +1 = opening on the left, -1 = on the
// right, 0 = none. Both sides open (wide area) doesn't count.
static int8_t opening_side(float left_cm, float right_cm){
    bool left_ok = ir_valid(left_cm), right_ok = ir_valid(right_cm);
    if (left_ok && right_cm > STEER_IR_MAX_CM) return -1;
    if (right_ok && left_cm > STEER_IR_MAX_CM) return +1;
    // The side that jumped, not the longer one: pressed against the left
    // wall, the left IR read ~10 and the right ~45, so at a left opening the
    // left jumped to ~30, still under the right, and the craft turned right
    if (left_ok && right_ok && ir_sum_avg > 0 &&
        left_cm + right_cm > ir_sum_avg + FSM_OPEN_SUM_CM)
        return (right_cm - ir_right_avg) > (left_cm - ir_left_avg) ? -1 : +1;
    return 0;
}

// True once cond has held for FSM_CONFIRM_MS without a break
static bool confirmed(bool cond, uint32_t now_ms){
    if (!cond) {
        cond_since_ms = 0;
        return false;
    }
    if (cond_since_ms == 0) cond_since_ms = now_ms ? now_ms : 1;
    return (uint32_t)(now_ms - cond_since_ms) >= FSM_CONFIRM_MS;
}

// The IR on the outer wall's side (away from the turn)
static float outer_ir(float left_cm, float right_cm){
    return (turn_dir > 0) ? right_cm : left_cm;
}

static bool heading_reached(float target_deg, float yaw_deg){
    return fabsf(yaw_deg - target_deg) <= FSM_TURN_DONE_DEG;
}

static bool timed_out(uint32_t now_ms, uint32_t limit_ms){
    return (uint32_t)(now_ms - state_start_ms) >= limit_ms;
}

// resume: going back to a turn state after Under bar. Rotate and Cross keep
// how far they got instead of starting over
static void enter(FsmState next, uint32_t now_ms, bool resume = false){
    state = next;
    state_start_ms = now_ms;
    cond_since_ms = 0;
    bar_boost_ms = 0;  // a boost only lasts while in Move

    switch (next) {
    case FSM_MOVE:
        // Hold the ideal heading of the new leg; IR balance takes over as
        // soon as both walls are in range. The outer wall is on the side
        // away from the turn (turn_dir 0 on the first leg: unknown)
        steer_init(turn_target, -turn_dir);
        ir_sum_avg = 0;  // the new leg's corridor may differ: learn it again
        walls_since_ms = 0;
        set_lift(leg_lift());  // this leg's lift: with or against the slope
        set_thrust(leg_thrust());
        imu_take_ax_min_g();   // drop the turn's and the landing's jolts
        break;
    case FSM_BRAKE:
        // Land at the opening so friction kills the leg's forward speed: in
        // run11 that speed alone carried the craft into the top wall about
        // 1 s into the turn. The servo is left alone (set to the turn's
        // deflection by the caller)
        set_lift(0);
        set_thrust(0);
        break;
    case FSM_TURN:
        if (!resume) {
            cross_checked = false;
            cross = false;
            // Watch for this turn's outer-wall hit (STEER_OUTER_HIT): the new
            // leg's outer wall is on the side away from the turn
            steer_hit_arm(-turn_dir);
        }
        // The turn at the bottom of the slope (after a downhill leg) has its own fans
        if (ending_leg_uphill()) {
            set_lift(FSM_TURN_LIFT_PERCENT);
            set_thrust(FSM_TURN_THRUST_PERCENT);
        } else {
            set_lift(FSM_TURN_AFTER_DOWNHILL_LIFT_PERCENT);
            set_thrust(FSM_TURN_AFTER_DOWNHILL_THRUST_PERCENT);
        }
        break;
    case FSM_STOP:
        // Land on the skirt so friction stops the craft: the next leg starts
        // from rest like the first one, instead of with the turn's momentum.
        // Thrust off too: with no lift the fan can't steer, only scrape
        set_lift(0);
        set_thrust(0);
        servo_set_angle(STEER_TRIM_DEG);
        break;
    case FSM_UNDER_BAR:
        // Land under the bar: both fans off. The servo stays where it was,
        // so the craft carries on in the same direction afterward
        under_bar_done = true;
        set_lift(0);
        set_thrust(0);
        break;
    case FSM_ADVANCE:
        // Straight ahead: servo centered, no steering. steer_update() here
        // saw the outer wall over 25 cm and pulled the nose toward it, away
        // from the turn
        advanced = true;
        servo_set_angle(STEER_TRIM_DEG);
        // Still on the leg that's ending, which is always uphill here
        set_lift(FSM_LIFT_AGAINST_SLOPE_PERCENT);
        set_thrust(FSM_ADVANCE_THRUST_PERCENT);
        break;
    case FSM_CROSS:
        // Drive at an angle toward the outer wall, then turn back to the leg
        cross_heading = turn_target - turn_dir * FSM_CROSS_ANGLE_DEG * STEER_YAW_SIGN;
        if (!resume) cross_back = false;
        set_lift(leg_lift());  // already on the new leg
        set_thrust(leg_thrust());
        break;
    default:
        break;
    }

    #ifdef DEBUG_VERBOSE
    char line[24];
    sprintf(line, "fsm: state %u\n", next);
    UART_transmit(line);
    #endif
}

void fsm_init(float yaw_deg, uint32_t now_ms){
    turn_target = yaw_deg;  // enter(FSM_MOVE) holds this
    turn_dir = 0;           // no turn yet: no outer wall side
    with_slope = FSM_FIRST_LEG_WITH_SLOPE;
    under_bar_done = false;
    enter(FSM_MOVE, now_ms);
}

FsmState fsm_update(float ir_left_cm, float ir_right_cm, float us_cm, float yaw_deg, uint32_t now_ms){
    // Outer-wall hit while the turn ends (STEER_OUTER_HIT, steering.h): late
    // in Rotate, then all of Stop and Cross. Move watches in steer_update()
    if (state == FSM_TURN || state == FSM_STOP || state == FSM_CROSS) {
        bool counts = state != FSM_TURN ||
                      fabsf(turn_target - yaw_deg) <= STEER_HIT_ROTATE_DEG;
        steer_hit_watch(ir_left_cm, ir_right_cm, counts, now_ms);
    }

    // The bar overhead, in any state: land under it, then carry on with
    // whatever the craft was doing
    if (state != FSM_UNDER_BAR && under_bar_seen(us_cm)) {
        bar_resume = state;
        enter(FSM_UNDER_BAR, now_ms);
        return state;
    }

    switch (state) {
    case FSM_MOVE: {
        steer_update(ir_left_cm, ir_right_cm, yaw_deg, now_ms);
        bar_boost(now_ms);  // a sudden stop: bar on the floor
        track_ir_sum(ir_left_cm, ir_right_cm);  // learns from the start of the leg

        // Only look for an opening once this leg's corridor has been in view
        // for a while. After a 180 the craft starts in the open area past the
        // divider tip, where one side reads open (run12: R 99 cm -> a second
        // turn as soon as FSM_MOVE_MIN_MS ran out). Both walls must be close:
        // run16 started the wait on a right reading of 85 cm past the tip,
        // and it went over 85 again 1.9 s later -> false turn
        if (walls_since_ms == 0 && ir_close(ir_left_cm) && ir_close(ir_right_cm))
            walls_since_ms = now_ms ? now_ms : 1;
        if (walls_since_ms == 0 || (uint32_t)(now_ms - walls_since_ms) < FSM_MOVE_MIN_MS) break;
        // In Move, turn_target is still the heading of this leg
        bool on_heading = fabsf(yaw_deg - turn_target) <= FSM_OPEN_MAX_OFF_DEG;
        int8_t side = on_heading ? opening_side(ir_left_cm, ir_right_cm) : 0;
        #ifdef FSM_ALTERNATE_TURNS
        // Never the same way twice in a row: an opening on the side of the
        // last turn isn't one (turn_dir is 0 before the first turn)
        if (side == turn_dir) side = 0;
        #endif
        if (confirmed(side != 0, now_ms)) {
            turn_dir = side;
            // From this leg's heading (the start yaw, then +/-180 per turn),
            // not the yaw now: on the floor's slope the craft holds the
            // center with its nose ~20 deg into the slope, and a 180 from
            // that leaning heading pointed the nose at the divider after
            // left turns (run21: yaw 21 -> target ~200, ended at 198)
            turn_target += turn_dir * 180.0f * STEER_YAW_SIGN;
            with_slope = !with_slope;  // the next leg runs the other way on the slope
            advanced = false;
            enter(FSM_BRAKE, now_ms);
            // Full deflection now, while the fans are off, so Rotate starts
            // without waiting for the servo to swing over
            steer_to_heading(turn_target, yaw_deg, now_ms);
        }
        break;
    }

    case FSM_BRAKE:
        if (timed_out(now_ms, FSM_BRAKE_MS)) {
            // Landed. Outer IR still long on the first Brake at the top of an
            // uphill leg: stopped short, go straight a bit more. Otherwise
            // rotate from (nearly) rest
            #ifdef FSM_USE_ADVANCE
            if (!advanced && ending_leg_uphill() &&
                outer_ir(ir_left_cm, ir_right_cm) > FSM_ADVANCE_CM)
                enter(FSM_ADVANCE, now_ms);
            else
            #endif
                enter(FSM_TURN, now_ms);
        }
        break;

    case FSM_UNDER_BAR:
        // Back to the state the bar interrupted, with its fans. Move
        // restarts the turn check's wait for the walls
        if (timed_out(now_ms, FSM_UNDER_BAR_MS))
            enter(bar_resume, now_ms, true);
        break;

    case FSM_ADVANCE: {
        float outer_cm = outer_ir(ir_left_cm, ir_right_cm);
        if (confirmed(ir_valid(outer_cm) && outer_cm < FSM_ADVANCE_CM, now_ms) ||
            timed_out(now_ms, FSM_ADVANCE_TIMEOUT_MS)) {
            enter(FSM_BRAKE, now_ms);
            // Full deflection again while landing, like the first Brake
            steer_to_heading(turn_target, yaw_deg, now_ms);
        }
        break;
    }

    case FSM_TURN:
        // Both 90 deg bends in one rotation: no stop at 90 in between
        steer_to_heading(turn_target, yaw_deg, now_ms);
        {
            // The craft keeps turning while the lift fan spins down and it
            // lands: cut the fans FSM_STOP_LEAD_DEG early (or at once if
            // it's already past 180)
            float remaining = (turn_target - yaw_deg) * turn_dir * STEER_YAW_SIGN;  // > 0 until 180
            // Once, FSM_CROSS_CHECK_DEG into the turn: the outer IR is about
            // square to the return corridor's outer wall. Too far from it ->
            // end the turn here and Cross over. Already close to it -> end
            // the turn here too, before the fan pushes the craft further
            // over into it (FSM_EARLY_STOP_CM)
            if (!cross_checked && remaining <= 180.0f - FSM_CROSS_CHECK_DEG) {
                cross_checked = true;
                float outer_cm = outer_ir(ir_left_cm, ir_right_cm);
                cross = outer_cm > FSM_CROSS_CHECK_CM;
                bool too_close = ir_valid(outer_cm) && outer_cm < FSM_EARLY_STOP_CM;
                if (cross || too_close) {
                    enter(FSM_STOP, now_ms);
                    break;
                }
            }
            if (remaining <= FSM_STOP_LEAD_DEG ||
                (heading_reached(turn_target, yaw_deg) && fabsf(imu_yaw_rate_dps()) < FSM_TURN_DONE_RATE) ||
                timed_out(now_ms, FSM_TURN_TIMEOUT_MS))
                enter(FSM_STOP, now_ms);
        }
        break;

    case FSM_STOP:
        if (timed_out(now_ms, FSM_STOP_MS))
            // lift and thrust back on: cross over first if the turn ended short
            enter(cross ? FSM_CROSS : FSM_MOVE, now_ms);
        break;

    case FSM_CROSS: {
        if (timed_out(now_ms, FSM_CROSS_TIMEOUT_MS)) {
            enter(FSM_MOVE, now_ms);
            break;
        }
        if (!cross_back) {
            // Crossing: hold the angle until far enough over
            steer_to_heading(cross_heading, yaw_deg, now_ms);
            float outer_cm = outer_ir(ir_left_cm, ir_right_cm);
            if (confirmed(ir_valid(outer_cm) && outer_cm <= FSM_CROSS_DONE_CM, now_ms))
                cross_back = true;
        } else {
            // Turning back to the leg with the full turn deflection. Move's
            // steering (max STEER_MAX_DEG) turned only 7 deg of the 60 in
            // the 0.6 s it took to hit the outer wall (run26). The front fan
            // also pushes the nose away from that wall while turning back
            steer_to_heading(turn_target, yaw_deg, now_ms);
            if (fabsf(yaw_deg - turn_target) <= STEER_IR_MAX_OFF_DEG)
                enter(FSM_MOVE, now_ms);
        }
        break;
    }
    }

    return state;
}
 