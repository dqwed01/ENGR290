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

static FsmState state = FSM_MOVE;
static uint32_t state_start_ms = 0;
static uint32_t cond_since_ms = 0;  // when the exit condition became true, 0 = not true
static float move_heading = 0;      // smoothed yaw while going straight
static float turn_target = 0;       // heading of the next leg (entry +/-180)
static int8_t turn_dir = 0;         // +1 = left (CCW), -1 = right
static float ir_sum_avg = 0;        // running average of left + right in Move, 0 = none yet
static uint32_t walls_since_ms = 0; // when both IRs first saw a wall this leg, 0 = not yet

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

// The wall beside the craft, as the steering sees it (STEER_IR_CLOSE_CM).
// Longer valid readings look past the divider tip or into an opening
static bool ir_close(float cm){
    return cm >= STEER_IR_MIN_CM && cm <= STEER_IR_CLOSE_CM;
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
        // soon as both walls are in range. The outer wall is on the side
        // away from the turn (turn_dir 0 on the first leg: unknown)
        steer_init(turn_target, -turn_dir);
        move_heading = turn_target;
        ir_sum_avg = 0;  // the new leg's corridor may differ: learn it again
        walls_since_ms = 0;
        set_lift(FSM_REGULAR_LIFT_PERCENT);  // full lift for the straightaway
        set_thrust(FSM_MOVE_THRUST_PERCENT);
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
        set_lift(FSM_TURN_LIFT_PERCENT);
        set_thrust(FSM_TURN_THRUST_PERCENT);
        break;
    case FSM_STOP:
        // Land on the skirt so friction stops the craft: the next leg starts
        // from rest like the first one, instead of with the turn's momentum.
        // Thrust off too: with no lift the fan can't steer, only scrape
        set_lift(0);
        set_thrust(0);
        servo_set_angle(STEER_TRIM_DEG);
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
    enter(FSM_MOVE, now_ms);
}

FsmState fsm_update(float ir_left_cm, float ir_right_cm, float yaw_deg, uint32_t now_ms){
    switch (state) {
    case FSM_MOVE: {
        steer_update(ir_left_cm, ir_right_cm, yaw_deg, now_ms);
        move_heading += MOVE_HEADING_ALPHA * (yaw_deg - move_heading);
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
        if (confirmed(side != 0, now_ms)) {
            turn_dir = side;
            // Measured from the smoothed heading so the steering's wobble at
            // the moment of the turn doesn't skew the 180
            turn_target = move_heading + turn_dir * 180.0f * STEER_YAW_SIGN;
            enter(FSM_BRAKE, now_ms);
            // Full deflection now, while the fans are off, so Rotate starts
            // without waiting for the servo to swing over
            steer_to_heading(turn_target, yaw_deg, now_ms);
        }
        break;
    }

    case FSM_BRAKE:
        if (timed_out(now_ms, FSM_BRAKE_MS))
            enter(FSM_TURN, now_ms);  // rotate from (nearly) rest
        break;

    case FSM_TURN:
        // Both 90 deg bends in one rotation: no stop at 90 in between
        steer_to_heading(turn_target, yaw_deg, now_ms);
        {
            // The craft keeps turning while the lift fan spins down and it
            // lands: cut the fans FSM_STOP_LEAD_DEG early (or at once if
            // it's already past 180)
            float remaining = (turn_target - yaw_deg) * turn_dir * STEER_YAW_SIGN;  // > 0 until 180
            if (remaining <= FSM_STOP_LEAD_DEG ||
                (heading_reached(turn_target, yaw_deg) && fabsf(imu_yaw_rate_dps()) < FSM_TURN_DONE_RATE) ||
                timed_out(now_ms, FSM_TURN_TIMEOUT_MS))
                enter(FSM_STOP, now_ms);
        }
        break;

    case FSM_STOP:
        if (timed_out(now_ms, FSM_STOP_MS))
            enter(FSM_MOVE, now_ms);  // lift and thrust back on, straight-line steering
        break;
    }

    return state;
}
