#ifndef FSM_H
#define FSM_H

#include <stdint.h>

// The course state machine (README: State machine). Sets both fans and the servo.
enum FsmState {
    FSM_MOVE = 0,   // go straight down the corridor
    FSM_BRAKE,      // fans off at the opening
    FSM_TURN,       // Rotate: one continuous 180
    FSM_STOP,       // fans off after the 180
    FSM_CROSS,      // turn ended short: cross toward the outer wall
    FSM_ADVANCE,    // braked short of the end wall: creep forward
    FSM_UNDER_BAR   // fans off under the overhead bar
};

// Start in Move, holding yaw_deg as the first leg's heading.
void fsm_init(float yaw_deg, uint32_t now_ms);

// Every control tick: IR distances (ir_read_cm()), the newest ultrasonic
// reading or US_NO_READING, and the integrated yaw (imu_read()).
FsmState fsm_update(float ir_left_cm, float ir_right_cm, float us_cm, float yaw_deg, uint32_t now_ms);

#endif
