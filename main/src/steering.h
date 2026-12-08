#ifndef STEERING_H
#define STEERING_H

#include <stdint.h>

#include "pins.h"

#define STEER_IR_LEFT_PIN    IR_SENSOR1_PIN
#define STEER_IR_RIGHT_PIN   IR_SENSOR2_PIN

#define STEER_SERVO_SIGN     (+1.0f)

#define STEER_YAW_SIGN       (+1.0f)

// Servo trim and deflection limits are in degrees.
#define STEER_TRIM_DEG       -3.0f

#define STEER_KP_IR          60.0f

#define STEER_KD_IR          25.0f

#define STEER_LAT_RATE_TAU_S 0.2f

#define STEER_KD_YAW_RATE    0.30f

#define STEER_KP_HEADING     1.0f

#define STEER_MAX_DEG        45.0f

#define STEER_IR_CLOSE_CM    50.0f

// Hysteresis prevents repeated switching between wall and heading control.
#define STEER_IR_CLOSE_HYST_CM 5.0f

#define STEER_WALL_CM        25.0f

#define STEER_KP_WALL        1.5f

#define STEER_KD_WALL        1.0f

#define STEER_FAR_WALL_MAX_DEG 15.0f

#define STEER_IR_MAX_OFF_DEG 20.0f

#define STEER_KP_TURN        1.5f

#define STEER_TURN_MAX_DEG   75.0f

#define STEER_TURN_LEFT_MAX_DEG 50.0f

#define STEER_KD_TURN        1.2f

#define STEER_IR_MIN_CM      8.0f

#define STEER_IR_MAX_CM      85.0f

enum SteerMode {
    STEER_IR = 0,
    STEER_HEADING,

    STEER_WALL

};

void steer_init(float yaw_deg, int8_t outer_side);

float steer_update(float ir_left_cm, float ir_right_cm, float yaw_deg, uint32_t now_ms);

float steer_to_heading(float target_yaw_deg, float yaw_deg, uint32_t now_ms);

#endif
