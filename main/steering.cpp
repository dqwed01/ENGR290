#include <avr/io.h>
#include <stdio.h>
#include <stdlib.h>
#include <math.h>

#include "src/pins.h"
#include "src/servo.h"
#include "src/steering.h"
#include "src/global.h"
#include "src/uart.h"
#include "src/imu.h"

/*
 * Bench check for the sign defines in steering.h (lift fan off, servo powered):
 *   1. Hold a hand ~15 cm in front of the LEFT sensor, the right one open
 *      (~30 cm). The fan should swing so it would turn the nose RIGHT.
 *      Wrong way: flip STEER_SERVO_SIGN. Nothing happens: check that the
 *      pins aren't swapped (STEER_IR_LEFT_PIN / STEER_IR_RIGHT_PIN).
 *   2. With both sensors blocked equally, rotate the craft by hand to the
 *      LEFT (CCW). The fan should swing the same way as in step 1, pushing
 *      back against the rotation. Opposite: flip STEER_YAW_SIGN.
 * Then find STEER_TRIM_DEG: lift on, thrust low, gains at 0, adjust until
 * the craft goes straight on its own.
 */

static float held_yaw = 0;        // heading to hold in STEER_HEADING mode
static float leg_yaw = 0;         // heading of this leg, from steer_init()
static SteerMode mode = STEER_IR;

static bool ir_valid(float cm){
    return cm >= STEER_IR_MIN_CM && cm <= STEER_IR_MAX_CM;
}

static float clampf(float x, float limit){
    if (x > limit)  return limit;
    if (x < -limit) return -limit;
    return x;
}

// CCW-positive yaw rate (deg/s) from the gyro, smoothed (see imu.h)
static float yaw_rate_ccw(){
    return STEER_YAW_SIGN * imu_yaw_rate_dps();
}

// turn_right > 0 turns the nose right. Clamps, maps to the servo, writes it.
static float apply(float turn_right, float limit_deg){
    turn_right = clampf(turn_right, limit_deg);
    float angle = STEER_TRIM_DEG + STEER_SERVO_SIGN * turn_right;
    servo_set_angle(angle);
    return angle;
}

void steer_init(float yaw_deg){
    held_yaw = STEER_YAW_SIGN * yaw_deg;
    leg_yaw = held_yaw;
    mode = STEER_IR;
    servo_set_angle(STEER_TRIM_DEG);
}

float steer_update(float ir_left_cm, float ir_right_cm, float yaw_deg, uint32_t now_ms){
    float yaw_ccw = STEER_YAW_SIGN * yaw_deg;

    // Rotating left (CCW) needs a right correction.
    (void)now_ms;
    float turn_right = STEER_KD_YAW_RATE * yaw_rate_ccw();

    if (fabsf(yaw_ccw - leg_yaw) > STEER_IR_MAX_OFF_DEG) {
        // Too crooked for IR balance to mean anything: steer back to the leg
        mode = STEER_HEADING;
        held_yaw = leg_yaw;
        turn_right += STEER_KP_HEADING * (yaw_ccw - held_yaw);
    } else if (ir_valid(ir_left_cm) && ir_valid(ir_right_cm)) {
        mode = STEER_IR;
        // > 0 when the nose points left or the craft sits closer to the
        // left wall: both need a right turn.
        float err = (ir_right_cm - ir_left_cm) / (ir_right_cm + ir_left_cm);
        turn_right += STEER_KP_IR * err;
        held_yaw = yaw_ccw;  // remember the heading while the walls agree
    } else {
        mode = STEER_HEADING;
        // Yawed left of the held heading -> turn right
        turn_right += STEER_KP_HEADING * (yaw_ccw - held_yaw);
    }

    float angle = apply(turn_right, STEER_MAX_DEG);

    #ifdef DEBUG_VERBOSE
    char a[8], l[8], r[8], line[48];
    dtostrf(angle, 1, 1, a);
    dtostrf(ir_left_cm, 1, 1, l);
    dtostrf(ir_right_cm, 1, 1, r);
    sprintf(line, "steer:%s L:%s R:%s mode:%u\n", a, l, r, mode);
    UART_transmit(line);
    #endif

    return angle;
}

float steer_to_heading(float target_yaw_deg, float yaw_deg, uint32_t now_ms){
    (void)now_ms;
    // Left of the target (CCW error > 0) -> turn right, and damp the rotation
    float error_ccw = STEER_YAW_SIGN * (yaw_deg - target_yaw_deg);
    float turn_right = STEER_KP_TURN * error_ccw + STEER_KD_TURN * yaw_rate_ccw();
    return apply(turn_right, STEER_TURN_MAX_DEG);
}

SteerMode steer_mode(){
    return mode;
}
