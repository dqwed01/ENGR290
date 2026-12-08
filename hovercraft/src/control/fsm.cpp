#include <math.h>

#include "fsm.h"
#include "steering.h"
#include "../config.h"
#include "../drivers/fans.h"
#include "../drivers/imu.h"
#include "../drivers/servo.h"
#include "../drivers/ultrasonic.h"

static FsmState state = FSM_MOVE;
static uint32_t state_start_ms = 0;
static uint32_t cond_since_ms = 0;   // when the exit condition became true, 0 = not true

// Legs and turns
static float turn_target = 0;        // in Move: this leg's heading; from the turn on: the next leg's
static int8_t turn_dir = 0;          // +1 = left (CCW), -1 = right, 0 = no turn yet
static bool with_slope = FSM_FIRST_LEG_WITH_SLOPE;  // turn_target's leg goes downhill

// Finding the opening
static float ir_sum_avg = 0;         // running average of L + R, 0 = none yet
static float ir_left_avg = 0;        // ...and of each side, to see which one opened
static float ir_right_avg = 0;
static uint32_t walls_since_ms = 0;  // both walls in view since, 0 = not yet

// The U-turn
static bool advanced = false;        // this turn has been through Advance
static bool cross_checked = false;   // Rotate has done its outer IR check
static bool cross = false;           // the turn ended short: Cross after Stop
static bool cross_back = false;      // Cross: far enough over, turning back
static float cross_heading = 0;

// Bars
static uint32_t bar_boost_ms = 0;    // floor-bar boost started at, 0 = off
static uint8_t under_bar_count = 0;  // ultrasonic readings in a row at the bar
static bool under_bar_done = false;  // once per run
static FsmState bar_resume = FSM_MOVE;  // the state the bar interrupted

// ---- Helpers ------------------------------------------------------------------

static uint8_t leg_lift(){
    return with_slope ? FSM_LIFT_WITH_SLOPE_PERCENT : FSM_LIFT_AGAINST_SLOPE_PERCENT;
}

static uint8_t leg_thrust(){
    return with_slope ? FSM_THRUST_WITH_SLOPE_PERCENT : FSM_THRUST_AGAINST_SLOPE_PERCENT;
}

// During a turn with_slope already describes the next leg, so the next leg
// going downhill means the one ending went uphill
static bool ending_leg_uphill(){
    return with_slope;
}

static bool ir_valid(float cm){
    return cm >= IR_MIN_CM && cm <= IR_MAX_CM;
}

// The wall beside the craft. Readings under IR_MIN_CM count too: the craft
// is against the wall (-1 is a failed read)
static bool ir_close(float cm){
    return cm >= 0 && cm <= IR_CLOSE_CM;
}

// The IR on the outer wall's side, away from the turn
static float outer_ir(float left_cm, float right_cm){
    return (turn_dir > 0) ? right_cm : left_cm;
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

static bool timed_out(uint32_t now_ms, uint32_t limit_ms){
    return (uint32_t)(now_ms - state_start_ms) >= limit_ms;
}

// ---- Finding the opening -------------------------------------------------------

// Learns what L + R reads between two walls, leaving out readings far from
// the average so an opening can't drag it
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

// +1 = opening on the left, -1 = on the right, 0 = none
static int8_t opening_side(float left_cm, float right_cm){
    bool left_ok = ir_valid(left_cm), right_ok = ir_valid(right_cm);
    if (left_ok && right_cm > IR_MAX_CM) return -1;
    if (right_ok && left_cm > IR_MAX_CM) return +1;
    if (left_ok && right_ok && ir_sum_avg > 0 &&
        left_cm + right_cm > ir_sum_avg + FSM_OPEN_SUM_CM)
        return (right_cm - ir_right_avg) > (left_cm - ir_left_avg) ? -1 : +1;
    return 0;
}

// ---- Bars -------------------------------------------------------------------------

// Floor bar: a backward jolt maxes both fans for FSM_BAR_LIFT_MS (Move only)
static void bar_boost(uint32_t now_ms){
    float ax_min = imu_take_ax_min_g();
    if (bar_boost_ms != 0) {
        if ((uint32_t)(now_ms - bar_boost_ms) >= FSM_BAR_LIFT_MS) {
            bar_boost_ms = 0;
            fans_set_lift(leg_lift());
            fans_set_thrust(leg_thrust());
        }
        return;
    }
    if (ax_min <= -FSM_BAR_JOLT_G) {
        bar_boost_ms = now_ms ? now_ms : 1;
        fans_set_lift(FSM_BAR_LIFT_PERCENT);
        fans_set_thrust(FSM_BAR_THRUST_PERCENT);
    }
}

// Overhead bar: FSM_UNDER_BAR_READINGS readings in a row at or under
// US_BAR_HEIGHT_CM. A tick without a new reading keeps the count
static bool under_bar_seen(float us_cm){
    if (under_bar_done || us_cm == US_NO_READING) return false;
    if (us_cm > US_BAR_HEIGHT_CM) {
        under_bar_count = 0;
        return false;
    }
    if (under_bar_count < 255) under_bar_count++;
    return under_bar_count >= FSM_UNDER_BAR_READINGS;
}

// ---- States -----------------------------------------------------------------------

// resume: back from Under bar. Rotate and Cross keep their progress
static void enter(FsmState next, uint32_t now_ms, bool resume = false){
    state = next;
    state_start_ms = now_ms;
    cond_since_ms = 0;
    bar_boost_ms = 0;

    switch (next) {
    case FSM_MOVE:
        steer_init(turn_target, -turn_dir);
        ir_sum_avg = 0;
        walls_since_ms = 0;
        fans_set_lift(leg_lift());
        fans_set_thrust(leg_thrust());
        imu_take_ax_min_g();  // drop the landing's jolt
        break;
    case FSM_BRAKE:
        // The caller sets the servo to the turn's full deflection
        fans_set_lift(0);
        fans_set_thrust(0);
        break;
    case FSM_ADVANCE:
        advanced = true;
        servo_set_angle(STEER_TRIM_DEG);
        fans_set_lift(FSM_LIFT_AGAINST_SLOPE_PERCENT);  // still on the uphill leg
        fans_set_thrust(FSM_ADVANCE_THRUST_PERCENT);
        break;
    case FSM_TURN:
        if (!resume) {
            cross_checked = false;
            cross = false;
            steer_hit_arm(-turn_dir);
        }
        if (ending_leg_uphill()) {
            fans_set_lift(FSM_TURN_LIFT_PERCENT);
            fans_set_thrust(FSM_TURN_THRUST_PERCENT);
        } else {
            fans_set_lift(FSM_TURN_AFTER_DOWNHILL_LIFT_PERCENT);
            fans_set_thrust(FSM_TURN_AFTER_DOWNHILL_THRUST_PERCENT);
        }
        break;
    case FSM_STOP:
        fans_set_lift(0);
        fans_set_thrust(0);
        servo_set_angle(STEER_TRIM_DEG);
        break;
    case FSM_CROSS:
        cross_heading = turn_target - turn_dir * FSM_CROSS_ANGLE_DEG * STEER_YAW_SIGN;
        if (!resume) cross_back = false;
        fans_set_lift(leg_lift());  // already on the new leg
        fans_set_thrust(leg_thrust());
        break;
    case FSM_UNDER_BAR:
        // The servo stays put so the craft keeps its direction afterward
        under_bar_done = true;
        fans_set_lift(0);
        fans_set_thrust(0);
        break;
    }
}

void fsm_init(float yaw_deg, uint32_t now_ms){
    turn_target = yaw_deg;
    turn_dir = 0;
    with_slope = FSM_FIRST_LEG_WITH_SLOPE;
    under_bar_done = false;
    enter(FSM_MOVE, now_ms);
}

FsmState fsm_update(float ir_left_cm, float ir_right_cm, float us_cm, float yaw_deg, uint32_t now_ms){
    // Outer-wall hit from late in Rotate through Stop and Cross
    if (state == FSM_TURN || state == FSM_STOP || state == FSM_CROSS) {
        bool counts = state != FSM_TURN ||
                      fabsf(turn_target - yaw_deg) <= STEER_HIT_ROTATE_DEG;
        steer_hit_watch(ir_left_cm, ir_right_cm, counts, now_ms);
    }

    if (state != FSM_UNDER_BAR && under_bar_seen(us_cm)) {
        bar_resume = state;
        enter(FSM_UNDER_BAR, now_ms);
        return state;
    }

    switch (state) {
    case FSM_MOVE: {
        steer_update(ir_left_cm, ir_right_cm, yaw_deg, now_ms);
        bar_boost(now_ms);
        track_ir_sum(ir_left_cm, ir_right_cm);

        if (walls_since_ms == 0 && ir_close(ir_left_cm) && ir_close(ir_right_cm))
            walls_since_ms = now_ms ? now_ms : 1;
        if (walls_since_ms == 0 || (uint32_t)(now_ms - walls_since_ms) < FSM_MOVE_MIN_MS) break;

        bool on_heading = fabsf(yaw_deg - turn_target) <= FSM_OPEN_MAX_OFF_DEG;
        int8_t side = on_heading ? opening_side(ir_left_cm, ir_right_cm) : 0;
        if (side == turn_dir) side = 0;  // turns alternate
        if (confirmed(side != 0, now_ms)) {
            turn_dir = side;
            turn_target += turn_dir * 180.0f * STEER_YAW_SIGN;  // from the leg's heading
            with_slope = !with_slope;
            advanced = false;
            enter(FSM_BRAKE, now_ms);
            steer_to_heading(turn_target, yaw_deg);  // swing the servo while landing
        }
        break;
    }

    case FSM_BRAKE:
        if (timed_out(now_ms, FSM_BRAKE_MS)) {
            if (!advanced && ending_leg_uphill() &&
                outer_ir(ir_left_cm, ir_right_cm) > FSM_ADVANCE_CM)
                enter(FSM_ADVANCE, now_ms);
            else
                enter(FSM_TURN, now_ms);
        }
        break;

    case FSM_ADVANCE: {
        float outer_cm = outer_ir(ir_left_cm, ir_right_cm);
        if (confirmed(ir_valid(outer_cm) && outer_cm < FSM_ADVANCE_CM, now_ms) ||
            timed_out(now_ms, FSM_ADVANCE_TIMEOUT_MS)) {
            enter(FSM_BRAKE, now_ms);
            steer_to_heading(turn_target, yaw_deg);
        }
        break;
    }

    case FSM_TURN: {
        steer_to_heading(turn_target, yaw_deg);
        float remaining = (turn_target - yaw_deg) * turn_dir * STEER_YAW_SIGN;  // > 0 until 180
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
        bool settled = fabsf(yaw_deg - turn_target) <= FSM_TURN_DONE_DEG &&
                       fabsf(imu_yaw_rate_dps()) < FSM_TURN_DONE_RATE;
        if (remaining <= FSM_STOP_LEAD_DEG || settled ||
            timed_out(now_ms, FSM_TURN_TIMEOUT_MS))
            enter(FSM_STOP, now_ms);
        break;
    }

    case FSM_STOP:
        if (timed_out(now_ms, FSM_STOP_MS))
            enter(cross ? FSM_CROSS : FSM_MOVE, now_ms);
        break;

    case FSM_CROSS:
        if (timed_out(now_ms, FSM_CROSS_TIMEOUT_MS)) {
            enter(FSM_MOVE, now_ms);
            break;
        }
        if (!cross_back) {
            steer_to_heading(cross_heading, yaw_deg);
            float outer_cm = outer_ir(ir_left_cm, ir_right_cm);
            if (confirmed(ir_valid(outer_cm) && outer_cm <= FSM_CROSS_DONE_CM, now_ms))
                cross_back = true;
        } else {
            steer_to_heading(turn_target, yaw_deg);
            if (fabsf(yaw_deg - turn_target) <= STEER_IR_MAX_OFF_DEG)
                enter(FSM_MOVE, now_ms);
        }
        break;

    case FSM_UNDER_BAR:
        if (timed_out(now_ms, FSM_UNDER_BAR_MS))
            enter(bar_resume, now_ms, true);
        break;
    }

    return state;
}
