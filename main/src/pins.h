#ifndef PINS_H
#define PINS_H

// PWM
#define SERVO_PWM       PB1   // OC1A
#define LIFT_FAN_PWM    PD6   // OC0A
#define THRUST_FAN_PWM  PD5   // OC0B

// IR sensors (ADC channels)
#define IR_SENSOR1_PIN  0     // left
#define IR_SENSOR2_PIN  1     // right

// Ultrasonic sensor
#define US1_ECHO        PB0
#define US1_TRIG        PB4

#endif
