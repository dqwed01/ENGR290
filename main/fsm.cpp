#include <avr/io.h>
#include <math.h>
#include <stdio.h>

#include "src/fsm.h"
#include "src/steering.h"
#include "src/pwm.h"
#include "src/global.h"
#include "src/uart.h"
#include "src/imu.h"

static FsmState state = FSM_MOVE;
static uint32_t state_start_ms = 0;
static uint32_t cond_since_ms = 0;  // when the exit condition became true, 0 = not true
static float move_heading = 0;      // smoothed yaw while going straight
static float turn_target = 0;       // heading of the next leg (entry +/-180)
static int8_t turn_dir = 0;         // +1 = left (CCW), -1 = right
static float ir_sum_avg = 0;        // running average of left + right in Move, 0 = none yet

// Per 20 ms tick: ~0.4 s time constant, averages out the steering's wobble
#define MOVE_HEADING_ALPHA 0.05f

static void set_thrust(uint8_t percent){
    pwm_set_duty(&OCR0B, 255, percent);  // thrust fan
}

static void set_lift(uint8_t percent){
    pwm_set_duty(&OCR0A, 255, percent);  // lift fan
}

static bool ir_valid(float cm){
    return cm >= STEER_IR_MIN_CM && cm <= STEER_IR_MAX_CM;
}

// Learns what left + right reads between two walls. Readings far from the
// average either way (an opening, or pressed against a wall) are left out,
// so they can't drag it
static void track_ir_sum(float left_cm, float right_cm){
    if (!ir_valid(left_cm) || !ir_valid(right_cm)) return;
    float sum = left_cm + right_cm;
    if (ir_sum_avg <= 0) {
        ir_sum_avg = sum;
    } else if (fabsf(sum - ir_sum_avg) < FSM_OPEN_SUM_CM) {
        ir_sum_avg += FSM_SUM_ALPHA * (sum - ir_sum_avg);
    }
}

// The FSM's "IRx_cm >> IRy_cm": +1 = opening on the left, -1 = on the
// right, 0 = none. Both sides open (wide area) doesn't count.
static int8_t opening_side(float left_cm, float right_cm){
    bool left_ok = ir_valid(left_cm), right_ok = ir_valid(right_cm);
    if (left_ok && right_cm > STEER_IR_MAX_CM) return -1;
    if (right_ok && left_cm > STEER_IR_MAX_CM) return +1;
    if (left_ok && right_ok && ir_sum_avg > 0 &&
        left_cm + right_cm > ir_sum_avg + FSM_OPEN_SUM_CM)
        return right_cm > left_cm ? -1 : +1;
    return 0;
}

// The FSM's "IRx_cm ~ IRy_cm"
static bool ir_balanced(float left_cm, float right_cm){
    if (!ir_valid(left_cm) || !ir_valid(right_cm)) return false;
    float hi = left_cm > right_cm ? left_cm : right_cm;
    float lo = left_cm > right_cm ? right_cm : left_cm;
    return hi < FSM_ALIGN_RATIO * lo;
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
        // Hold the ideal heading of the new leg; IR balance takes over as
        // soon as both walls are in range
        steer_init(turn_target);
        move_heading = turn_target;
        ir_sum_avg = 0;  // the new leg's corridor may differ: learn it again
        set_lift(FSM_REGULAR_LIFT_PERCENT);  // full lift for the straightaway
        set_thrust(FSM_MOVE_THRUST_PERCENT);
        break;
    case FSM_APPROACH:
        set_lift(FSM_APPROACH_LIFT_PERCENT);  // reduce lift to slow down
        break;
    case FSM_TURN:
        set_thrust(FSM_TURN_THRUST_PERCENT);
        break;
    case FSM_ALIGN:
        // The 180 is done: back to the straight-line settings. Align used to
        // keep the turn thrust until Move, pushing the craft at the walls
        // while it settled
        set_lift(FSM_REGULAR_LIFT_PERCENT);  // reduced lift lasts through the turn
        set_thrust(FSM_MOVE_THRUST_PERCENT);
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
    enter(FSM_MOVE, now_ms);
}

FsmState fsm_update(float ir_left_cm, float ir_right_cm, float yaw_deg, uint32_t now_ms){
    switch (state) {
    case FSM_MOVE: {
        steer_update(ir_left_cm, ir_right_cm, yaw_deg, now_ms);
        move_heading += MOVE_HEADING_ALPHA * (yaw_deg - move_heading);
        track_ir_sum(ir_left_cm, ir_right_cm);  // learns from the start of the leg

        if (!timed_out(now_ms, FSM_MOVE_MIN_MS)) break;
        // In Move, turn_target is still the heading of this leg
        bool on_heading = fabsf(yaw_deg - turn_target) <= FSM_OPEN_MAX_OFF_DEG;
        int8_t side = on_heading ? opening_side(ir_left_cm, ir_right_cm) : 0;
        if (confirmed(side != 0, now_ms)) {
            turn_dir = side;
            // Measured from the smoothed heading so the steering's wobble at
            // the moment of the turn doesn't skew the 180
            turn_target = move_heading + turn_dir * 180.0f * STEER_YAW_SIGN;
            enter(FSM_APPROACH, now_ms);
        }
        break;
    }

    case FSM_APPROACH:
        // Delay over: start the turn this tick. Steering back to
        // move_heading first was a one-tick kick the wrong way just before
        // the turn (servo -6 to -18 in run1/3/4)
        if (timed_out(now_ms, FSM_TURN_DELAY_MS)) {
            enter(FSM_TURN, now_ms);
            steer_to_heading(turn_target, yaw_deg, now_ms);
            break;
        }
        // Heading only: with one wall gone, IR balance would pull toward
        // the opening early
        steer_to_heading(move_heading, yaw_deg, now_ms);
        break;

    case FSM_TURN:
        // Both 90 deg bends in one rotation: no stop at 90 in between
        steer_to_heading(turn_target, yaw_deg, now_ms);
        if ((heading_reached(turn_target, yaw_deg) && fabsf(imu_yaw_rate_dps()) < FSM_TURN_DONE_RATE) ||
            timed_out(now_ms, FSM_TURN_TIMEOUT_MS))
            enter(FSM_ALIGN, now_ms);
        break;

    case FSM_ALIGN:
        steer_to_heading(turn_target, yaw_deg, now_ms);
        if (confirmed(ir_balanced(ir_left_cm, ir_right_cm), now_ms) ||
            timed_out(now_ms, FSM_ALIGN_TIMEOUT_MS))
            enter(FSM_MOVE, now_ms);
        break;
    }

    return state;
}
