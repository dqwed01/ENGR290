#ifndef STEERING_H
#define STEERING_H

#include <stdint.h>

// Servo control from the IR sensors and yaw (README: Straight-line control).
// Every function sets the servo and returns the angle it set.

// Start of a leg: hold heading_deg. outer_side is where the outer wall is
// after a turn: +1 left, -1 right, 0 on the first leg.
void steer_init(float heading_deg, int8_t outer_side);

// Straight-line control in Move, every control tick.
float steer_update(float ir_left_cm, float ir_right_cm, float yaw_deg, uint32_t now_ms);

// Turning toward target_deg, every control tick.
float steer_to_heading(float target_deg, float yaw_deg);

// Outer-wall hit detection around the end of a turn. Arm when Rotate starts;
// watch every tick of Rotate, Stop and Cross (Move watches by itself).
// counts = false while a hit can't count yet.
void steer_hit_arm(int8_t outer_side);
void steer_hit_watch(float ir_left_cm, float ir_right_cm, bool counts, uint32_t now_ms);

#endif
