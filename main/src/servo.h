#ifndef SERVO_H
#define SERVO_H

// Timer1 ticks are 0.5 us: 20 ms period and 1.5 ms centre pulse.
#define SERVO_PWM_TOP     39999
#define SERVO_PWM_CENTER  3000
#define SERVO_MAX_ANGLE   80.0f
#define SERVO_TICKS_PER_DEG 20.0f

void servo_init(void);
void servo_set_angle(float angle);

#endif
