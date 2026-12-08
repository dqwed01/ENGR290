#include <math.h>

#include "src/servo.h"
#include "src/steering.h"
#include "src/imu.h"

enum SteerMode {
    STEER_IR = 0,     // both walls close: IR balance
    STEER_HEADING,    // heading hold
    STEER_WALL,       // wall follow
    STEER_NO_CENTER   // after an outer-wall hit: heading hold for the rest of the leg
};

static float leg_yaw = 0;             // this leg's heading, anchored to the IRs
static float leg_yaw_gyro = 0;        // this leg's heading as steer_init() gave it
static uint32_t steady_since_ms = 0;  // IR balance steady since, 0 = not steady
static uint32_t anchor_prev_ms = 0;   // last anchor step
static SteerMode mode = STEER_IR;
static int8_t outer_side = 0;         // +1 = left, -1 = right, 0 = unknown (first leg)

// Outer-wall hit: armed by steer_hit_arm() at the start of each Rotate and
// kept through Stop, Cross and the new leg
static int8_t hit_outer = 0;              // side of the outer wall being watched, 0 = not armed
static bool no_center = false;            // hit the outer wall: no centering this leg
static uint32_t hit_window_start_ms = 0;  // Move's first steer_update(), 0 = not yet
static uint32_t hit_ir_ms = 0;            // last outer IR reading under STEER_HIT_IR_CM
static uint32_t hit_jolt_ms = 0;          // last jolt away from the outer wall

// Sideways damping: smoothed rate of change of the IR error or of the
// followed wall's distance (mostly the craft's sideways speed)
#define LAT_NONE       0
#define LAT_BALANCE    1
#define LAT_LEFT_WALL  2
#define LAT_RIGHT_WALL 3
static uint8_t lat_src = LAT_NONE;  // what lat_prev measures; a change restarts it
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

// Both walls close enough for IR balance, with hysteresis around
// STEER_IR_CLOSE_CM
static bool both_close(float left_cm, float right_cm){
    float limit = (mode == STEER_IR) ? STEER_IR_CLOSE_CM + STEER_IR_CLOSE_HYST_CM
                                     : STEER_IR_CLOSE_CM - STEER_IR_CLOSE_HYST_CM;
    return left_cm >= STEER_IR_MIN_CM && left_cm <= limit &&
           right_cm >= STEER_IR_MIN_CM && right_cm <= limit;
}

static bool valid_far(float cm){
    return cm >= STEER_IR_MIN_CM && cm <= STEER_IR_MAX_CM;
}

static float clampf(float x, float limit){
    if (x > limit)  return limit;
    if (x < -limit) return -limit;
    return x;
}

// Wall follow, as a turn-right amount: keep STEER_WALL_CM from the wall.
// far caps the pull toward it at STEER_FAR_WALL_MAX_DEG
static float follow_wall(bool left_wall, float cm, bool far, float yaw_ccw, uint32_t now_ms){
    float pull = STEER_KP_WALL * (cm - STEER_WALL_CM);  // > 0: too far, steer toward
    if (far && pull > STEER_FAR_WALL_MAX_DEG) pull = STEER_FAR_WALL_MAX_DEG;
    pull += STEER_KD_WALL * lateral_rate(left_wall ? LAT_LEFT_WALL : LAT_RIGHT_WALL, cm, now_ms);
    float turn_right = left_wall ? -pull : pull;
    // Steer back toward the leg's heading too, so the craft slides over
    // instead of pointing at the wall
    turn_right += STEER_KP_HEADING * (yaw_ccw - leg_yaw);
    return turn_right;
}

// While IR balance is steady, pull leg_yaw toward the current yaw
static void anchor_leg(float err, float err_rate, float yaw_ccw, uint32_t now_ms){
    bool steady = fabsf(err) < STEER_ANCHOR_ERR &&
                  fabsf(err_rate) < STEER_ANCHOR_LAT_RATE &&
                  fabsf(imu_yaw_rate_dps()) < STEER_ANCHOR_YAW_RATE;
    if (!steady) {
        steady_since_ms = 0;
        return;
    }
    // A gap (another mode ran in between) restarts the wait
    if (steady_since_ms != 0 && (uint32_t)(now_ms - anchor_prev_ms) > 100UL) steady_since_ms = 0;
    if (steady_since_ms == 0) {
        steady_since_ms = now_ms ? now_ms : 1;
        anchor_prev_ms = now_ms;
        return;
    }
    float dt = (uint32_t)(now_ms - anchor_prev_ms) * 0.001f;
    anchor_prev_ms = now_ms;
    if ((uint32_t)(now_ms - steady_since_ms) < STEER_ANCHOR_MIN_MS) return;
    leg_yaw += dt / (STEER_ANCHOR_TAU_S + dt) * (yaw_ccw - leg_yaw);
    leg_yaw = leg_yaw_gyro + clampf(leg_yaw - leg_yaw_gyro, STEER_ANCHOR_MAX_DEG);
}

void steer_hit_arm(int8_t outer){
    hit_outer = outer;
    no_center = false;
    hit_window_start_ms = 0;
    hit_ir_ms = 0;
    hit_jolt_ms = 0;
    float ay_max, ay_min;
    imu_take_ay_peaks(&ay_max, &ay_min);  // drop the leg's and Brake's jolts
}

void steer_hit_watch(float ir_left_cm, float ir_right_cm, bool counts, uint32_t now_ms){
    float ay_max, ay_min;
    imu_take_ay_peaks(&ay_max, &ay_min);  // every tick, so each look is fresh
    if (!counts || hit_outer == 0 || no_center) return;
    uint32_t stamp = now_ms ? now_ms : 1;

    float outer_cm = (hit_outer > 0) ? ir_left_cm : ir_right_cm;
    if (outer_cm >= STEER_IR_MIN_CM && outer_cm <= STEER_HIT_IR_CM) hit_ir_ms = stamp;

    // The wall pushes the craft away from it. away_sign is +1 when that push
    // reads as +ay
    float away_sign = -hit_outer * STEER_AY_LEFT_SIGN;
    float jolt = (away_sign > 0) ? ay_max : -ay_min;
    if (jolt >= STEER_HIT_JOLT_G) hit_jolt_ms = stamp;

    if (hit_ir_ms != 0 && hit_jolt_ms != 0) {
        uint32_t gap = (hit_ir_ms > hit_jolt_ms) ? hit_ir_ms - hit_jolt_ms
                                                 : hit_jolt_ms - hit_ir_ms;
        if (gap <= STEER_HIT_PAIR_MS) no_center = true;
    }
}

// CCW-positive yaw rate (deg/s)
static float yaw_rate_ccw(){
    return STEER_YAW_SIGN * imu_yaw_rate_dps();
}

// turn_right > 0 turns the nose right. Clamps, maps to the servo, writes it
static float apply(float turn_right, float limit_deg){
    turn_right = clampf(turn_right, limit_deg);
    float angle = STEER_TRIM_DEG + STEER_SERVO_SIGN * turn_right;
    servo_set_angle(angle);
    return angle;
}

void steer_init(float yaw_deg, int8_t outer){
    leg_yaw = STEER_YAW_SIGN * yaw_deg;
    leg_yaw_gyro = leg_yaw;
    steady_since_ms = 0;
    outer_side = outer;
    hit_window_start_ms = 0;  // a hit during the turn (no_center) is kept
    // Not IR balance yet: it has to start below the lower hysteresis limit
    mode = STEER_HEADING;
    lat_src = LAT_NONE;
    servo_set_angle(STEER_TRIM_DEG);
}

float steer_update(float ir_left_cm, float ir_right_cm, float yaw_deg, uint32_t now_ms){
    float yaw_ccw = STEER_YAW_SIGN * yaw_deg;

    // Rotating left (CCW) needs a right correction
    float turn_right = STEER_KD_YAW_RATE * yaw_rate_ccw();

    // Outer-wall hit early in the leg
    if (hit_window_start_ms == 0) hit_window_start_ms = now_ms ? now_ms : 1;
    steer_hit_watch(ir_left_cm, ir_right_cm,
                    (uint32_t)(now_ms - hit_window_start_ms) <= STEER_HIT_WINDOW_MS, now_ms);

    if (no_center) {
        mode = STEER_NO_CENTER;
        lat_src = LAT_NONE;
        turn_right += STEER_KP_HEADING * (yaw_ccw - leg_yaw);
        // Small push off a wall only when nearly touching it
        if (ir_left_cm >= STEER_IR_MIN_CM && ir_left_cm < STEER_HIT_PUSH_CM)
            turn_right += STEER_KP_WALL * (STEER_HIT_PUSH_CM - ir_left_cm);
        if (ir_right_cm >= STEER_IR_MIN_CM && ir_right_cm < STEER_HIT_PUSH_CM)
            turn_right -= STEER_KP_WALL * (STEER_HIT_PUSH_CM - ir_right_cm);
    } else if (fabsf(yaw_ccw - leg_yaw) > STEER_IR_MAX_OFF_DEG) {
        // Too crooked for the IRs to mean anything: back to the leg's heading
        mode = STEER_HEADING;
        lat_src = LAT_NONE;
        turn_right += STEER_KP_HEADING * (yaw_ccw - leg_yaw);
    } else if (both_close(ir_left_cm, ir_right_cm)) {
        mode = STEER_IR;
        // > 0 when the nose points left or the craft sits closer to the left
        // wall: both need a right turn
        float err = (ir_right_cm - ir_left_cm) / (ir_right_cm + ir_left_cm);
        turn_right += STEER_KP_IR * err;
        float err_rate = lateral_rate(LAT_BALANCE, err, now_ms);
        turn_right += STEER_KD_IR * err_rate;
        anchor_leg(err, err_rate, yaw_ccw, now_ms);
    } else if (ir_close(ir_left_cm) || ir_close(ir_right_cm)) {
        // One wall beside the craft: follow it (the nearer one if both are
        // inside the hysteresis band)
        mode = STEER_WALL;
        bool left_wall = ir_close(ir_left_cm) &&
                         (!ir_close(ir_right_cm) || ir_left_cm <= ir_right_cm);
        turn_right += follow_wall(left_wall, left_wall ? ir_left_cm : ir_right_cm,
                                  false, yaw_ccw, now_ms);
    } else if (outer_side != 0 &&
               valid_far((outer_side > 0) ? ir_left_cm : ir_right_cm)) {
        // After a 180 the craft sits too far from the outer wall. Only the
        // outer IR is trusted this far out: the inner one looks past the tip
        mode = STEER_WALL;
        bool left_wall = outer_side > 0;
        turn_right += follow_wall(left_wall, left_wall ? ir_left_cm : ir_right_cm,
                                  true, yaw_ccw, now_ms);
    } else {
        mode = STEER_HEADING;
        lat_src = LAT_NONE;
        turn_right += STEER_KP_HEADING * (yaw_ccw - leg_yaw);
    }

    return apply(turn_right, STEER_MAX_DEG);
}

float steer_to_heading(float target_yaw_deg, float yaw_deg){
    // Left of the target (CCW error > 0) -> turn right, and damp the rotation
    float error_ccw = STEER_YAW_SIGN * (yaw_deg - target_yaw_deg);
    float turn_right = STEER_KP_TURN * error_ccw + STEER_KD_TURN * yaw_rate_ccw();
    return apply(turn_right, STEER_TURN_MAX_DEG);
}
