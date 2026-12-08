#include <avr/io.h>
#include <math.h>

#include "src/fsm.h"
#include "src/steering.h"
#include "src/servo.h"
#include "src/pwm.h"
#include "src/imu.h"
#include "src/ultrasonic.h"

static FsmState state = FSM_MOVE;
static uint32_t state_start_ms = 0;
static uint32_t cond_since_ms = 0;  // when the exit condition became true, 0 = not true
static float turn_target = 0;       // in Move: this leg's heading; from the turn on: the next leg's
static int8_t turn_dir = 0;         // +1 = left (CCW), -1 = right, 0 = no turn yet
static float ir_sum_avg = 0;        // running average of left + right in Move, 0 = none yet
static float ir_left_avg = 0;       // ...and of each side alone, to see which one opened
static float ir_right_avg = 0;
static uint32_t walls_since_ms = 0; // when both IRs first saw a wall this leg, 0 = not yet
static bool cross_checked = false;  // Rotate has checked the outer IR this turn
static bool cross = false;          // the turn ended short: Cross after Stop
static float cross_heading = 0;     // Cross: heading toward the outer wall
static bool cross_back = false;     // Cross: far enough over, turning back to the leg
static bool advanced = false;       // this turn has already been through Advance
static bool with_slope = FSM_FIRST_LEG_WITH_SLOPE;  // turn_target's leg goes downhill
static uint32_t bar_boost_ms = 0;   // when the floor-bar boost started, 0 = not boosting
static uint8_t under_bar_count = 0; // ultrasonic readings in a row at the bar
static bool under_bar_done = false; // the craft has already stopped under the bar

static void set_thrust(uint8_t percent){
    pwm_set_duty(&OCR0B, 255, percent);
}

static void set_lift(uint8_t percent){
    pwm_set_duty(&OCR0A, 255, percent);
}

// Fans for the leg the craft is on now (turn_target's leg)
static uint8_t leg_lift(){
    return with_slope ? FSM_LIFT_WITH_SLOPE_PERCENT : FSM_LIFT_AGAINST_SLOPE_PERCENT;
}

static uint8_t leg_thrust(){
    return with_slope ? FSM_THRUST_WITH_SLOPE_PERCENT : FSM_THRUST_AGAINST_SLOPE_PERCENT;
}

// During a turn: true if the leg that's ending went uphill. with_slope has
// already flipped to the next leg, so the next leg going downhill means
// this one went uphill
static bool ending_leg_uphill(){
    return with_slope;
}

// A backward jolt in Move (a bar on the floor) maxes both fans for
// FSM_BAR_LIFT_MS
static void bar_boost(uint32_t now_ms){
    float ax_min = imu_take_ax_min_g();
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
}

// True once FSM_UNDER_BAR_READINGS readings in a row are at or under
// US_BAR_HEIGHT. A tick with no new reading leaves the count as it is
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

// Close enough to be the wall beside the craft. Longer readings look past
// the divider tip or into an opening
static bool ir_close(float cm){
    return cm >= STEER_IR_MIN_CM && cm <= STEER_IR_CLOSE_CM;
}

// Learns what left + right reads between two walls. Only with both walls
// close, and readings far from the average (an opening, or pressed against
// a wall) are left out so they can't drag it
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
    if (left_ok && right_cm > STEER_IR_MAX_CM) return -1;
    if (right_ok && left_cm > STEER_IR_MAX_CM) return +1;
    // The side that jumped, not the longer one: off center, the side that
    // opened can still read shorter than the other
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

static void enter(FsmState next, uint32_t now_ms){
    state = next;
    state_start_ms = now_ms;
    cond_since_ms = 0;
    bar_boost_ms = 0;
    under_bar_count = 0;

    switch (next) {
    case FSM_MOVE:
        // Hold the new leg's heading. The outer wall is on the side away
        // from the turn (unknown on the first leg)
        steer_init(turn_target, -turn_dir);
        ir_sum_avg = 0;
        walls_since_ms = 0;
        set_lift(leg_lift());
        set_thrust(leg_thrust());
        imu_take_ax_min_g();  // drop the turn's and the landing's jolts
        break;
    case FSM_BRAKE:
        // The caller has already set the servo to the turn's deflection
        set_lift(0);
        set_thrust(0);
        break;
    case FSM_TURN:
        cross_checked = false;
        cross = false;
        steer_hit_arm(-turn_dir);
        if (ending_leg_uphill()) {
            set_lift(FSM_TURN_LIFT_PERCENT);
            set_thrust(FSM_TURN_THRUST_PERCENT);
        } else {
            set_lift(FSM_TURN_AFTER_DOWNHILL_LIFT_PERCENT);
            set_thrust(FSM_TURN_AFTER_DOWNHILL_THRUST_PERCENT);
        }
        break;
    case FSM_STOP:
        set_lift(0);
        set_thrust(0);
        servo_set_angle(STEER_TRIM_DEG);
        break;
    case FSM_UNDER_BAR:
        under_bar_done = true;
        set_lift(0);
        set_thrust(0);
        servo_set_angle(STEER_TRIM_DEG);
        break;
    case FSM_ADVANCE:
        // Servo centered: steering here would pull the nose toward the far
        // outer wall, away from the turn
        advanced = true;
        servo_set_angle(STEER_TRIM_DEG);
        set_lift(FSM_LIFT_AGAINST_SLOPE_PERCENT);  // still on the uphill leg
        set_thrust(FSM_ADVANCE_THRUST_PERCENT);
        break;
    case FSM_CROSS:
        cross_heading = turn_target - turn_dir * FSM_CROSS_ANGLE_DEG * STEER_YAW_SIGN;
        cross_back = false;
        set_lift(leg_lift());  // already on the new leg
        set_thrust(leg_thrust());
        break;
    default:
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
    // Watch for an outer-wall hit at the end of the turn: late in Rotate,
    // then all of Stop and Cross. Move watches in steer_update()
    if (state == FSM_TURN || state == FSM_STOP || state == FSM_CROSS) {
        bool counts = state != FSM_TURN ||
                      fabsf(turn_target - yaw_deg) <= STEER_HIT_ROTATE_DEG;
        steer_hit_watch(ir_left_cm, ir_right_cm, counts, now_ms);
    }

    switch (state) {
    case FSM_MOVE: {
        steer_update(ir_left_cm, ir_right_cm, yaw_deg, now_ms);
        bar_boost(now_ms);
        if (under_bar_seen(us_cm)) {
            enter(FSM_UNDER_BAR, now_ms);
            break;
        }
        track_ir_sum(ir_left_cm, ir_right_cm);

        // Only look for an opening once both walls have been close for
        // FSM_MOVE_MIN_MS
        if (walls_since_ms == 0 && ir_close(ir_left_cm) && ir_close(ir_right_cm))
            walls_since_ms = now_ms ? now_ms : 1;
        if (walls_since_ms == 0 || (uint32_t)(now_ms - walls_since_ms) < FSM_MOVE_MIN_MS) break;

        bool on_heading = fabsf(yaw_deg - turn_target) <= FSM_OPEN_MAX_OFF_DEG;
        int8_t side = on_heading ? opening_side(ir_left_cm, ir_right_cm) : 0;
        if (side == turn_dir) side = 0;  // never the same way twice in a row
        if (confirmed(side != 0, now_ms)) {
            turn_dir = side;
            // From this leg's heading, not the current yaw: on the slope the
            // craft holds the center with its nose angled into the slope
            turn_target += turn_dir * 180.0f * STEER_YAW_SIGN;
            with_slope = !with_slope;
            advanced = false;
            enter(FSM_BRAKE, now_ms);
            // Full deflection now, while the fans are off, so Rotate starts
            // without waiting for the servo to swing over
            steer_to_heading(turn_target, yaw_deg);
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

    case FSM_UNDER_BAR:
        // Back to Move on the same leg with the leg's fans
        if (timed_out(now_ms, FSM_UNDER_BAR_MS))
            enter(FSM_MOVE, now_ms);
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
        // Once, FSM_CROSS_CHECK_DEG into the turn: stop here if the craft is
        // short of the return corridor or already close to its outer wall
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
            // Hold the angle until far enough over
            steer_to_heading(cross_heading, yaw_deg);
            float outer_cm = outer_ir(ir_left_cm, ir_right_cm);
            if (confirmed(ir_valid(outer_cm) && outer_cm <= FSM_CROSS_DONE_CM, now_ms))
                cross_back = true;
        } else {
            // Turn back with the full turn deflection: Move's smaller limit
            // turns too slowly to avoid the outer wall
            steer_to_heading(turn_target, yaw_deg);
            if (fabsf(yaw_deg - turn_target) <= STEER_IR_MAX_OFF_DEG)
                enter(FSM_MOVE, now_ms);
        }
        break;
    }

    return state;
}
