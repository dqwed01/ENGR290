#ifndef PINS_H
#define PINS_H

#include <avr/io.h>

#define LIFT_FAN_PIN    PD6   // OC0A
#define THRUST_FAN_PIN  PD5   // OC0B
#define SERVO_PIN       PB1   // OC1A
#define US_TRIG_PIN     PB4
#define US_ECHO_PIN     PB0
#define IR_LEFT_ADC     0     // ADC0
#define IR_RIGHT_ADC    1     // ADC1
// IMU: TWI on SDA = PC4 (A4), SCL = PC5 (A5)

#endif
