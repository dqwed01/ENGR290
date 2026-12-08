#ifndef SERVO_H
#define SERVO_H

// Steering servo on Timer1 fast PWM: 20 ms period, 1.5 ms pulse at center.
void servo_init();

// Degrees from center, clamped to +/-SERVO_MAX_DEG.
void servo_set_angle(float angle_deg);

#endif
