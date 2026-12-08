#include <avr/io.h>
#include <math.h>

#include "src/fsm.h"
#include "src/steering.h"
#include "src/servo.h"
#include "src/pwm.h"
#include "src/global.h"
#include "src/imu.h"

static FsmState state = FSM_MOVE;
static uint32_t state_start_ms = 0;
static uint32_t cond_since_ms = 0;
static float turn_target = 0;
static int8_t turn_dir = 0;
static float ir_sum_avg = 0;
static uint32_t walls_since_ms = 0;
static bool cross_checked = false;
static bool cross = false;
static float cross_heading = 0;
static bool cross_back = false;
static bool advanced = false;
static bool with_slope = FSM_FIRST_LEG_WITH_SLOPE;

static void set_thrust(uint8_t percent){
    pwm_set_duty(&OCR0B, 255, percent);
}

static void set_lift(uint8_t percent){
    pwm_set_duty(&OCR0A, 255, percent);
}

static uint8_t leg_lift(){
    return with_slope ? FSM_LIFT_WITH_SLOPE_PERCENT : FSM_LIFT_AGAINST_SLOPE_PERCENT;
}

static uint8_t leg_thrust(){
    return with_slope ? FSM_THRUST_WITH_SLOPE_PERCENT : FSM_THRUST_AGAINST_SLOPE_PERCENT;
}

static bool ir_valid(float cm){
    return cm >= STEER_IR_MIN_CM && cm <= STEER_IR_MAX_CM;
}

static bool ir_close(float cm){
    return cm >= STEER_IR_MIN_CM && cm <= STEER_IR_CLOSE_CM;
}

static void track_ir_sum(float left_cm, float right_cm){
    if (!ir_close(left_cm) || !ir_close(right_cm)) return;
    float sum = left_cm + right_cm;
    if (ir_sum_avg <= 0) {
        ir_sum_avg = sum;
    } else if (fabsf(sum - ir_sum_avg) < FSM_OPEN_SUM_CM) {
        ir_sum_avg += FSM_SUM_ALPHA * (sum - ir_sum_avg);
    }
}

static int8_t opening_side(float left_cm, float right_cm){
    bool left_ok = ir_valid(left_cm), right_ok = ir_valid(right_cm);
    if (left_ok && right_cm > STEER_IR_MAX_CM) return -1;
    if (right_ok && left_cm > STEER_IR_MAX_CM) return +1;
    if (left_ok && right_ok && ir_sum_avg > 0 &&
        left_cm + right_cm > ir_sum_avg + FSM_OPEN_SUM_CM)
        return right_cm > left_cm ? -1 : +1;
    return 0;
}

static bool confirmed(bool cond, uint32_t now_ms){
    if (!cond) {
        cond_since_ms = 0;
        return false;
    }
    if (cond_since_ms == 0) cond_since_ms = now_ms ? now_ms : 1;
    return (uint32_t)(now_ms - cond_since_ms) >= FSM_CONFIRM_MS;
}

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

    switch (next) {
    case FSM_MOVE:

        steer_init(turn_target, -turn_dir);
        ir_sum_avg = 0;
        walls_since_ms = 0;
        set_lift(leg_lift());
        set_thrust(leg_thrust());
        break;
    case FSM_BRAKE:

        set_lift(0);
        set_thrust(0);
        break;
    case FSM_TURN:
        cross_checked = false;
        cross = false;
        set_lift(FSM_TURN_LIFT_PERCENT);
        set_thrust(FSM_TURN_THRUST_PERCENT);
        break;
    case FSM_STOP:

        set_lift(0);
        set_thrust(0);
        servo_set_angle(STEER_TRIM_DEG);
        break;
    case FSM_ADVANCE:

        advanced = true;
        servo_set_angle(STEER_TRIM_DEG);

        set_lift(with_slope ? FSM_LIFT_AGAINST_SLOPE_PERCENT : FSM_LIFT_WITH_SLOPE_PERCENT);
        set_thrust(FSM_ADVANCE_THRUST_PERCENT);
        break;
    case FSM_CROSS:

        cross_heading = turn_target - turn_dir * FSM_CROSS_ANGLE_DEG * STEER_YAW_SIGN;
        cross_back = false;
        set_lift(leg_lift());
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
    enter(FSM_MOVE, now_ms);
}

FsmState fsm_update(float ir_left_cm, float ir_right_cm, float yaw_deg, uint32_t now_ms){
    switch (state) {
    case FSM_MOVE: {
        steer_update(ir_left_cm, ir_right_cm, yaw_deg, now_ms);
        track_ir_sum(ir_left_cm, ir_right_cm);

        if (walls_since_ms == 0 && ir_close(ir_left_cm) && ir_close(ir_right_cm))
            walls_since_ms = now_ms ? now_ms : 1;
        if (walls_since_ms == 0 || (uint32_t)(now_ms - walls_since_ms) < FSM_MOVE_MIN_MS) break;

        bool on_heading = fabsf(yaw_deg - turn_target) <= FSM_OPEN_MAX_OFF_DEG;
        int8_t side = on_heading ? opening_side(ir_left_cm, ir_right_cm) : 0;
        if (confirmed(side != 0, now_ms)) {
            turn_dir = side;

            turn_target += turn_dir * 180.0f * STEER_YAW_SIGN;
            with_slope = !with_slope; // Each U-turn reverses the slope direction.
            advanced = false;
            enter(FSM_BRAKE, now_ms);

            steer_to_heading(turn_target, yaw_deg, now_ms);
        }
        break;
    }

    case FSM_BRAKE:
        if (timed_out(now_ms, FSM_BRAKE_MS)) {
                enter(FSM_TURN, now_ms);
        }
        break;

    case FSM_ADVANCE: {
        float outer_cm = outer_ir(ir_left_cm, ir_right_cm);
        if (confirmed(ir_valid(outer_cm) && outer_cm < FSM_ADVANCE_CM, now_ms) ||
            timed_out(now_ms, FSM_ADVANCE_TIMEOUT_MS)) {
            enter(FSM_BRAKE, now_ms);

            steer_to_heading(turn_target, yaw_deg, now_ms);
        }
        break;
    }

    case FSM_TURN:

        steer_to_heading(turn_target, yaw_deg, now_ms);
        {
            float remaining = (turn_target - yaw_deg) * turn_dir * STEER_YAW_SIGN;

            if (!cross_checked && remaining <= 180.0f - FSM_CROSS_CHECK_DEG) {
                cross_checked = true;
                cross = outer_ir(ir_left_cm, ir_right_cm) > FSM_CROSS_CHECK_CM;
                if (cross) {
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

            enter(cross ? FSM_CROSS : FSM_MOVE, now_ms);
        break;

    case FSM_CROSS: {
        if (timed_out(now_ms, FSM_CROSS_TIMEOUT_MS)) {
            enter(FSM_MOVE, now_ms);
            break;
        }
        if (!cross_back) {
            steer_to_heading(cross_heading, yaw_deg, now_ms);
            float outer_cm = outer_ir(ir_left_cm, ir_right_cm);
            if (confirmed(ir_valid(outer_cm) && outer_cm <= FSM_CROSS_DONE_CM, now_ms))
                cross_back = true;
        } else {
            steer_to_heading(turn_target, yaw_deg, now_ms);
            if (fabsf(yaw_deg - turn_target) <= STEER_IR_MAX_OFF_DEG)
                enter(FSM_MOVE, now_ms);
        }
        break;
    }
    }

    return state;
}
