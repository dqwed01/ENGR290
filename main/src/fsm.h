#ifndef FSM_H
#define FSM_H

#include <stdint.h>

// Fan duty cycles are percentages.
#define FSM_REGULAR_LIFT_PERCENT  70

#define FSM_LIFT_WITH_SLOPE_PERCENT     80
#define FSM_LIFT_AGAINST_SLOPE_PERCENT  85

// Zero starts uphill; each U-turn reverses the slope direction.
#define FSM_FIRST_LEG_WITH_SLOPE   0

#define FSM_TURN_LIFT_PERCENT     65

#define FSM_MOVE_THRUST_PERCENT   50

#define FSM_THRUST_WITH_SLOPE_PERCENT     35
#define FSM_THRUST_AGAINST_SLOPE_PERCENT  50

#define FSM_TURN_THRUST_PERCENT   70

// Turn when the IR distance sum rises above its average or one side opens.
#define FSM_OPEN_SUM_CM       15.0f

#define FSM_SUM_ALPHA         0.02f

#define FSM_OPEN_MAX_OFF_DEG  30.0f

#define FSM_CONFIRM_MS        40UL

#define FSM_MOVE_MIN_MS       1500UL

// Brake and stop durations are in milliseconds.
#define FSM_BRAKE_MS          500UL

#define FSM_ADVANCE_CM        20.0f

#define FSM_ADVANCE_THRUST_PERCENT 50

#define FSM_ADVANCE_TIMEOUT_MS 3000UL

#define FSM_STOP_LEAD_DEG     10.0f

#define FSM_TURN_DONE_DEG     15.0f
#define FSM_TURN_DONE_RATE    40.0f

#define FSM_TURN_TIMEOUT_MS   5000UL

// Cross toward the outer wall when the turn ends short of the return corridor.
#define FSM_CROSS_CHECK_DEG   135.0f

#define FSM_CROSS_ANGLE_DEG   60.0f

#define FSM_CROSS_CHECK_CM    48.0f

#define FSM_CROSS_DONE_CM     45.0f

#define FSM_CROSS_TIMEOUT_MS  5000UL

#define FSM_STOP_MS           400UL

enum FsmState {
    FSM_MOVE = 0,
    FSM_BRAKE,
    FSM_TURN,
    FSM_STOP,
    FSM_CROSS,
    FSM_ADVANCE
};

void fsm_init(float yaw_deg, uint32_t now_ms);

// Update every 20 ms with fresh IR distances in cm and yaw in degrees.
FsmState fsm_update(float ir_left_cm, float ir_right_cm, float yaw_deg, uint32_t now_ms);

#endif
