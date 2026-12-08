#include <avr/io.h>
#include <math.h>

#include "src/pins.h"
#include "src/servo.h"
#include "src/steering.h"
#include "src/global.h"
#include "src/imu.h"

static float held_yaw = 0;
static float leg_yaw = 0;
static SteerMode mode = STEER_IR;
static int8_t outer_side = 0;

#define LAT_NONE       0
#define LAT_BALANCE    1
#define LAT_LEFT_WALL  2
#define LAT_RIGHT_WALL 3
static uint8_t lat_src = LAT_NONE;
static float lat_prev = 0;
static uint32_t lat_prev_ms = 0;
static float lat_rate = 0;

static float lateral_rate(uint8_t src, float value, uint32_t now_ms){
    if (src != lat_src) {
        lat_src = src;
        lat_prev = value;
        lat_prev_ms = now_ms;
        lat_rate = 0;
        return 0;
    }
    float dt = (uint32_t)(now_ms - lat_prev_ms) * 0.001f;
    if (dt <= 0) return lat_rate;
    float raw = (value - lat_prev) / dt;
    lat_rate += dt / (STEER_LAT_RATE_TAU_S + dt) * (raw - lat_rate);
    lat_prev = value;
    lat_prev_ms = now_ms;
    return lat_rate;
}

static bool ir_close(float cm){
    return cm >= STEER_IR_MIN_CM && cm <= STEER_IR_CLOSE_CM;
}

static bool both_close(float left_cm, float right_cm){
    float limit = (mode == STEER_IR) ? STEER_IR_CLOSE_CM + STEER_IR_CLOSE_HYST_CM
                                     : STEER_IR_CLOSE_CM - STEER_IR_CLOSE_HYST_CM;
    return left_cm >= STEER_IR_MIN_CM && left_cm <= limit &&
           right_cm >= STEER_IR_MIN_CM && right_cm <= limit;
}

static bool valid_far(float cm){
    return cm >= STEER_IR_MIN_CM && cm <= STEER_IR_MAX_CM;
}

static float follow_wall(bool left_wall, float cm, bool far, float yaw_ccw, uint32_t now_ms){
    float pull = STEER_KP_WALL * (cm - STEER_WALL_CM);
    if (far && pull > STEER_FAR_WALL_MAX_DEG) pull = STEER_FAR_WALL_MAX_DEG;

    pull += STEER_KD_WALL * lateral_rate(left_wall ? LAT_LEFT_WALL : LAT_RIGHT_WALL, cm, now_ms);

    float turn_right = left_wall ? -pull : pull;

    turn_right += STEER_KP_HEADING * (yaw_ccw - leg_yaw);
    return turn_right;
}

static float clampf(float x, float limit){
    if (x > limit)  return limit;
    if (x < -limit) return -limit;
    return x;
}

static float yaw_rate_ccw(){
    return STEER_YAW_SIGN * imu_yaw_rate_dps();
}

static float apply(float turn_right, float limit_deg){
    turn_right = clampf(turn_right, limit_deg);
    float angle = STEER_TRIM_DEG + STEER_SERVO_SIGN * turn_right;
    servo_set_angle(angle);
    return angle;
}

void steer_init(float yaw_deg, int8_t outer){
    held_yaw = STEER_YAW_SIGN * yaw_deg;
    leg_yaw = held_yaw;
    outer_side = outer;

    mode = STEER_HEADING;
    lat_src = LAT_NONE;
    servo_set_angle(STEER_TRIM_DEG);
}

float steer_update(float ir_left_cm, float ir_right_cm, float yaw_deg, uint32_t now_ms){
    float yaw_ccw = STEER_YAW_SIGN * yaw_deg;

    float turn_right = STEER_KD_YAW_RATE * yaw_rate_ccw();

    if (fabsf(yaw_ccw - leg_yaw) > STEER_IR_MAX_OFF_DEG) {
        mode = STEER_HEADING;
        lat_src = LAT_NONE;
        held_yaw = leg_yaw;
        turn_right += STEER_KP_HEADING * (yaw_ccw - held_yaw);
    } else if (both_close(ir_left_cm, ir_right_cm)) {
        mode = STEER_IR;

        float err = (ir_right_cm - ir_left_cm) / (ir_right_cm + ir_left_cm);
        turn_right += STEER_KP_IR * err;

        turn_right += STEER_KD_IR * lateral_rate(LAT_BALANCE, err, now_ms);
        held_yaw = yaw_ccw;
    } else if (ir_close(ir_left_cm) || ir_close(ir_right_cm)) {
        mode = STEER_WALL;

        bool left_wall = ir_close(ir_left_cm) &&
                         (!ir_close(ir_right_cm) || ir_left_cm <= ir_right_cm);
        turn_right += follow_wall(left_wall, left_wall ? ir_left_cm : ir_right_cm,
                                  false, yaw_ccw, now_ms);
        held_yaw = yaw_ccw;
    } else if (outer_side != 0 &&
               valid_far((outer_side > 0) ? ir_left_cm : ir_right_cm)) {
        mode = STEER_WALL;

        bool left_wall = outer_side > 0;
        turn_right += follow_wall(left_wall, left_wall ? ir_left_cm : ir_right_cm,
                                  true, yaw_ccw, now_ms);
        held_yaw = yaw_ccw;
    } else {
        mode = STEER_HEADING;
        lat_src = LAT_NONE;

        turn_right += STEER_KP_HEADING * (yaw_ccw - held_yaw);
    }

    float angle = apply(turn_right, STEER_MAX_DEG);

    return angle;
}

// Turn toward the target and damp rotation with the measured yaw rate.
float steer_to_heading(float target_yaw_deg, float yaw_deg, uint32_t now_ms){
    (void)now_ms;

    float error_ccw = STEER_YAW_SIGN * (yaw_deg - target_yaw_deg);
    float turn_right = STEER_KP_TURN * error_ccw + STEER_KD_TURN * yaw_rate_ccw();

    if (error_ccw < 0 && turn_right < -STEER_TURN_LEFT_MAX_DEG)
        turn_right = -STEER_TURN_LEFT_MAX_DEG;
    return apply(turn_right, STEER_TURN_MAX_DEG);
}
