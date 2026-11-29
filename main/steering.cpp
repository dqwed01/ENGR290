#include <avr/io.h>
#include <stdio.h>
#include <stdlib.h>

#include "src/pins.h"
#include "src/servo.h"
#include "src/steering.h"
#include "src/global.h"
#include "src/uart.h"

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
static float last_yaw = 0;
static uint32_t last_ms = 0;
static SteerMode mode = STEER_IR;

static bool ir_valid(float cm){
    return cm >= STEER_IR_MIN_CM && cm <= STEER_IR_MAX_CM;
}

static float clampf(float x, float limit){
    if (x > limit)  return limit;
    if (x < -limit) return -limit;
    return x;
}

void steer_init(float yaw_deg){
    held_yaw = yaw_deg;
    last_yaw = yaw_deg;
    last_ms = 0;
    mode = STEER_IR;
    servo_set_angle(STEER_TRIM_DEG);
}

float steer_update(float ir_left_cm, float ir_right_cm, float yaw_deg, uint32_t now_ms){
    // Yaw rate from the integrated yaw. Smoother than a single gyro sample
    // because it averages every IMU reading since the last call.
    float yaw_ccw = STEER_YAW_SIGN * yaw_deg;
    float yaw_rate_ccw = 0;
    if (last_ms != 0 && now_ms != last_ms) {
        float dt = (now_ms - last_ms) * 0.001f;
        yaw_rate_ccw = STEER_YAW_SIGN * (yaw_deg - last_yaw) / dt;
    }
    last_yaw = yaw_deg;
    last_ms = now_ms;

    // Positive = turn right. Rotating left (CCW) needs a right correction.
    float turn_right = STEER_KD_YAW_RATE * yaw_rate_ccw;

    if (ir_valid(ir_left_cm) && ir_valid(ir_right_cm)) {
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

    turn_right = clampf(turn_right, STEER_MAX_DEG);
    float angle = STEER_TRIM_DEG + STEER_SERVO_SIGN * turn_right;
    servo_set_angle(angle);

    #ifdef DEBUGGING_VERBOSE
    char a[8], l[8], r[8], line[48];
    dtostrf(angle, 1, 1, a);
    dtostrf(ir_left_cm, 1, 1, l);
    dtostrf(ir_right_cm, 1, 1, r);
    sprintf(line, "steer:%s L:%s R:%s mode:%u\n", a, l, r, mode);
    UART_transmit(line);
    #endif

    return angle;
}

SteerMode steer_mode(){
    return mode;
}
