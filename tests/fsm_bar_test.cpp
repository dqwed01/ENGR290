#include <assert.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>

#include "src/fsm.h"
#include "src/imu.h"
#include "src/pwm.h"
#include "src/servo.h"
#include "src/steering.h"
#include "src/ultrasonic.h"

volatile uint8_t OCR0A = 0, OCR0B = 0;
static unsigned steer_calls = 0, steer_inits = 0;
static float servo_angle = 0, heading_target = 0;

// Capture requested duty percentages, so checks describe actuator behavior
// independently of the PWM register's scale.
void pwm_set_duty(volatile uint8_t* reg, uint8_t top, uint8_t percent) {
    assert(top == 255);
    *reg = percent;
}
void servo_set_angle(float angle) { servo_angle = angle; }
void steer_init(float yaw, int8_t) { ++steer_inits; heading_target = yaw; }
float steer_update(float, float, float, uint32_t) { ++steer_calls; return 0; }
float steer_to_heading(float target, float, uint32_t) { heading_target = target; return 0; }
float imu_yaw_rate_dps() { return 0; }

static FsmState tick(uint32_t now, float us = US_NO_READING, bool fresh = false,
                     float left = 25, float right = 25, float yaw = 0) {
    return fsm_update(left, right, yaw, now, us, fresh);
}

static void fans(uint8_t lift, uint8_t thrust) {
    assert(OCR0A == lift);
    assert(OCR0B == thrust);
}

static uint32_t enter_bar(uint32_t start = 100) {
    fsm_init(0, start);
    fans(FSM_REGULAR_LIFT_PERCENT, FSM_MOVE_THRUST_PERCENT);
    assert(tick(start + 100, FSM_BAR_DETECT_CM, true) == FSM_MOVE);
    assert(tick(start + 200, FSM_BAR_DETECT_CM, true) == FSM_BAR);
    fans(0, FSM_MOVE_THRUST_PERCENT);
    return start + 200;
}

static void detection_requires_new_valid_samples() {
    fsm_init(0, 100);
    assert(tick(200, FSM_BAR_DETECT_CM, true) == FSM_MOVE);
    for (uint32_t t = 220; t < 300; t += 20)
        assert(tick(t, FSM_BAR_DETECT_CM, false) == FSM_MOVE);
    assert(tick(300, FSM_BAR_DETECT_CM, true) == FSM_BAR);

    const float reset_values[] = {
        US_NO_READING, 0, 1.9f, NAN, INFINITY, US_OUT_OF_RANGE,
        US_OUT_OF_RANGE + 1, FSM_BAR_DETECT_CM + 0.1f
    };
    for (float invalid_or_far : reset_values) {
        fsm_init(0, 100);
        assert(tick(200, 20, true) == FSM_MOVE);
        assert(tick(300, invalid_or_far, true) == FSM_MOVE);
        assert(tick(400, 20, true) == FSM_MOVE);
        assert(tick(500, 20, true) == FSM_BAR);
    }
}

static void clearance_requires_fresh_confirmation_and_hold() {
    uint32_t entered = enter_bar();
    unsigned before = steer_calls;
    assert(tick(entered + 100, FSM_BAR_CLEAR_CM, true) == FSM_BAR);
    assert(tick(entered + 200, US_OUT_OF_RANGE, true) == FSM_BAR);
    assert(steer_calls == before + 2); // straight steering continues under the bar
    fans(0, FSM_MOVE_THRUST_PERCENT);
    assert(tick(entered + FSM_BAR_HOLD_MS, US_OUT_OF_RANGE, false) == FSM_BAR);
    assert(tick(entered + FSM_BAR_HOLD_MS + 20, US_OUT_OF_RANGE, true) == FSM_MOVE);
    fans(FSM_REGULAR_LIFT_PERCENT, FSM_MOVE_THRUST_PERCENT);

    entered = enter_bar();
    // Even after the full hold, one far measurement is not enough.
    assert(tick(entered + FSM_BAR_HOLD_MS, US_OUT_OF_RANGE, true) == FSM_BAR);
    assert(tick(entered + FSM_BAR_HOLD_MS + 20, US_OUT_OF_RANGE, false) == FSM_BAR);
    assert(tick(entered + FSM_BAR_HOLD_MS + 100, US_OUT_OF_RANGE, true) == FSM_MOVE);
}

static void hysteresis_and_errors_extend_the_hold() {
    const float blocked_values[] = {
        FSM_BAR_CLEAR_CM - 0.1f, US_NO_READING, NAN, INFINITY, US_OUT_OF_RANGE + 1
    };
    for (float blocked : blocked_values) {
        uint32_t entered = enter_bar();
        assert(tick(entered + 100, US_OUT_OF_RANGE, true) == FSM_BAR);
        uint32_t blocked_at = entered + 200;
        assert(tick(blocked_at, blocked, true) == FSM_BAR);
        assert(tick(blocked_at + 100, US_OUT_OF_RANGE, true) == FSM_BAR);
        assert(tick(blocked_at + FSM_BAR_HOLD_MS - 1, US_OUT_OF_RANGE, true) == FSM_BAR);
        fans(0, FSM_MOVE_THRUST_PERCENT);
        assert(tick(blocked_at + FSM_BAR_HOLD_MS, US_OUT_OF_RANGE, true) == FSM_MOVE);
    }
}

static void timeout_lands_until_a_new_run() {
    uint32_t entered = enter_bar();
    assert(tick(entered + FSM_BAR_TIMEOUT_MS - 1, US_NO_READING, true) == FSM_BAR);
    assert(tick(entered + FSM_BAR_TIMEOUT_MS, US_OUT_OF_RANGE, true) == FSM_HALT);
    fans(0, 0);
    assert(servo_angle == STEER_TRIM_DEG);
    unsigned before = steer_calls;
    assert(tick(entered + FSM_BAR_TIMEOUT_MS + 100, US_OUT_OF_RANGE, true) == FSM_HALT);
    assert(tick(entered + FSM_BAR_TIMEOUT_MS + 200, US_OUT_OF_RANGE, true) == FSM_HALT);
    assert(steer_calls == before);
    fans(0, 0);
    fsm_init(7, entered + FSM_BAR_TIMEOUT_MS + 300);
    fans(FSM_REGULAR_LIFT_PERCENT, FSM_MOVE_THRUST_PERCENT);
    assert(heading_target == 7);
    assert(tick(entered + FSM_BAR_TIMEOUT_MS + 400, US_OUT_OF_RANGE, true) == FSM_MOVE);
}

static void timers_cross_uint32_rollover() {
    uint32_t entered = enter_bar(UINT32_MAX - 500);
    assert(tick(entered + 100, US_OUT_OF_RANGE, true) == FSM_BAR);
    assert(tick(entered + FSM_BAR_HOLD_MS - 1, US_OUT_OF_RANGE, true) == FSM_BAR);
    assert(tick(entered + FSM_BAR_HOLD_MS, US_OUT_OF_RANGE, true) == FSM_MOVE);

    entered = enter_bar(UINT32_MAX - 500);
    assert(tick(entered + FSM_BAR_TIMEOUT_MS - 1, US_NO_READING, true) == FSM_BAR);
    assert(tick(entered + FSM_BAR_TIMEOUT_MS, US_NO_READING, true) == FSM_HALT);
    fans(0, 0);
}

static uint32_t start_left_brake() {
    fsm_init(0, 100);
    assert(tick(120) == FSM_MOVE);
    assert(tick(1620, US_OUT_OF_RANGE, true, 90, 25) == FSM_MOVE);
    assert(tick(1660, US_OUT_OF_RANGE, false, 90, 25) == FSM_BRAKE);
    fans(0, 0);
    assert(heading_target == 180 * STEER_YAW_SIGN);
    return 1660;
}

static uint32_t start_left_turn() {
    uint32_t brake = start_left_brake();
    assert(tick(1760, 20, true) == FSM_BRAKE);
    assert(tick(1860, 20, true) == FSM_BRAKE);
    // At the threshold the first Brake can proceed directly to Rotate.
    assert(tick(brake + FSM_BRAKE_MS, 20, true, 25, FSM_ADVANCE_CM) == FSM_TURN);
    fans(FSM_TURN_LIFT_PERCENT, FSM_TURN_THRUST_PERCENT);
    return brake + FSM_BRAKE_MS;
}

static void normal_turn_ignores_us_and_resets_confirmation() {
    uint32_t turn = start_left_turn();
    assert(tick(turn + 100, 20, true, 25, 25, 90) == FSM_TURN);
    assert(tick(turn + 200, 20, true, 25, 25, 170) == FSM_STOP);
    fans(0, 0);
    assert(tick(turn + 300, 20, true, 25, 25, 180) == FSM_STOP);
    uint32_t resume = turn + 200 + FSM_STOP_MS;
    assert(tick(resume, 20, true, 25, 25, 180) == FSM_MOVE);
    fans(FSM_REGULAR_LIFT_PERCENT, FSM_MOVE_THRUST_PERCENT);
    assert(tick(resume + 100, 20, true, 25, 25, 180) == FSM_MOVE);
    assert(tick(resume + 200, 20, true, 25, 25, 180) == FSM_BAR);
}

static void cross_turn_ignores_us() {
    uint32_t turn = start_left_turn();
    assert(tick(turn + 100, 20, true, 25, 60, FSM_CROSS_CHECK_DEG) == FSM_STOP);
    uint32_t crossing = turn + 100 + FSM_STOP_MS;
    assert(tick(crossing, 20, true, 25, 60, 150) == FSM_CROSS);
    fans(FSM_REGULAR_LIFT_PERCENT, FSM_MOVE_THRUST_PERCENT);
    assert(tick(crossing + 100, 20, true, 25, 60, 120) == FSM_CROSS);
    assert(tick(crossing + 200, 20, true, 25, 40, 120) == FSM_CROSS);
    assert(tick(crossing + 200 + FSM_CONFIRM_MS, 20, true, 25, 40, 120) == FSM_CROSS);
    assert(tick(crossing + 300, 20, true, 25, 40, 180) == FSM_MOVE);
    assert(heading_target == 180 * STEER_YAW_SIGN);
}

static uint32_t start_left_advance() {
    uint32_t brake = start_left_brake();
    uint32_t advance = brake + FSM_BRAKE_MS;
    assert(tick(advance, 20, true, 25, FSM_ADVANCE_CM + 1) == FSM_ADVANCE);
    fans(FSM_REGULAR_LIFT_PERCENT, FSM_ADVANCE_THRUST_PERCENT);
    assert(servo_angle == STEER_TRIM_DEG);
    return advance;
}

static void advance_ignores_us_and_confirms_outer_wall() {
    uint32_t advance = start_left_advance();
    unsigned before = steer_calls;
    // Equality does not finish Advance: it needs a valid reading under 20 cm.
    // Repeated fresh near US readings must not replace the turn with Bar.
    assert(tick(advance + 100, 20, true, 25, FSM_ADVANCE_CM) == FSM_ADVANCE);
    assert(tick(advance + 200, 20, true, 25, FSM_ADVANCE_CM - 1) == FSM_ADVANCE);
    assert(tick(advance + 220, 20, true, 25, -1) == FSM_ADVANCE);
    assert(tick(advance + 260, 20, true, 25, FSM_ADVANCE_CM - 1) == FSM_ADVANCE);
    assert(tick(advance + 260 + FSM_CONFIRM_MS - 1, 20, true,
                25, FSM_ADVANCE_CM - 1) == FSM_ADVANCE);
    fans(FSM_REGULAR_LIFT_PERCENT, FSM_ADVANCE_THRUST_PERCENT);
    assert(steer_calls == before); // Advance intentionally uses a centered servo
    assert(servo_angle == STEER_TRIM_DEG);

    uint32_t brake = advance + 260 + FSM_CONFIRM_MS;
    assert(tick(brake, 20, true, 25, FSM_ADVANCE_CM - 1) == FSM_BRAKE);
    fans(0, 0);
    assert(heading_target == 180 * STEER_YAW_SIGN);
    // The outer reading can rise again during landing; Advance runs only once.
    assert(tick(brake + FSM_BRAKE_MS - 1, 20, true, 25, 60) == FSM_BRAKE);
    assert(tick(brake + FSM_BRAKE_MS, 20, true, 25, 60) == FSM_TURN);
    fans(FSM_TURN_LIFT_PERCENT, FSM_TURN_THRUST_PERCENT);
}

static void advance_timeout_brakes_then_rotates_without_repeating() {
    uint32_t advance = start_left_advance();
    assert(tick(advance + 100, 20, true, 25, 60) == FSM_ADVANCE);
    assert(tick(advance + FSM_ADVANCE_TIMEOUT_MS - 1, 20, true, 25, -1) == FSM_ADVANCE);
    uint32_t brake = advance + FSM_ADVANCE_TIMEOUT_MS;
    assert(tick(brake, 20, true, 25, 60) == FSM_BRAKE);
    fans(0, 0);
    assert(heading_target == 180 * STEER_YAW_SIGN);
    assert(tick(brake + FSM_BRAKE_MS, 20, true, 25, 60) == FSM_TURN);
    fans(FSM_TURN_LIFT_PERCENT, FSM_TURN_THRUST_PERCENT);
}

static void bar_resume_preserves_leg_and_turn_guard() {
    fsm_init(0, 100);
    assert(tick(120) == FSM_MOVE); // corridor acquired here
    assert(tick(1620, 20, true) == FSM_MOVE);
    assert(tick(1720, 20, true) == FSM_BAR);
    unsigned inits_before = steer_inits;
    // An opening while under the bar must not start a turn.
    assert(tick(1820, US_OUT_OF_RANGE, true, 90, 25) == FSM_BAR);
    assert(tick(1720 + FSM_BAR_HOLD_MS, US_OUT_OF_RANGE, true, 90, 25) == FSM_MOVE);
    assert(steer_inits == inits_before); // retain current heading/steering history
    uint32_t opening_at = 1740 + FSM_BAR_HOLD_MS;
    assert(tick(opening_at, US_OUT_OF_RANGE, false, 90, 25) == FSM_MOVE);
    assert(tick(opening_at + FSM_CONFIRM_MS, US_OUT_OF_RANGE, false, 90, 25) == FSM_BRAKE);
}

int main() {
    detection_requires_new_valid_samples();
    clearance_requires_fresh_confirmation_and_hold();
    hysteresis_and_errors_extend_the_hold();
    timeout_lands_until_a_new_run();
    timers_cross_uint32_rollover();
    normal_turn_ignores_us_and_resets_confirmation();
    cross_turn_ignores_us();
    advance_ignores_us_and_confirms_outer_wall();
    advance_timeout_brakes_then_rotates_without_repeating();
    bar_resume_preserves_leg_and_turn_guard();
    puts("FSM bar tests passed (10 scenarios)");
}
