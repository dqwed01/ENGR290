# ENGR 290 Hovercraft

Firmware for an autonomous hovercraft on an Arduino Nano (ATmega328P, 16 MHz), written in bare-metal AVR C++ without the Arduino libraries. The craft runs the course on its own: it goes straight down each corridor, takes a 180° turn at each end, and lands for 2 s when it passes under the overhead bar.

## Hardware

| Part | Connection | Driven by |
| --- | --- | --- |
| Lift fan | PD6 (OC0A) | Timer0 phase-correct PWM, 122.5 Hz |
| Thrust fan (on the steering servo) | PD5 (OC0B) | Timer0 phase-correct PWM, 122.5 Hz |
| Steering servo | PB1 (OC1A) | Timer1 fast PWM, 20 ms period, 1.5 ms center |
| MPU6050 IMU | TWI (A4/A5) | Polled at 100 Hz: yaw from the integrated gyro |
| 2 × Sharp GP2Y0A21 IR (left, right) | ADC0, ADC1 | Median of 5 reads + moving average |
| Ultrasonic sensor | Trig PB4, Echo PB0 | Echo pulse timed against Timer2 |

Timer2 also provides the 1 ms system tick (`timer_millis()`).

## State machine

![FSM diagram](docs/fsm/fsm.svg)

Every 20 ms the main loop reads both IR sensors and calls `fsm_update()`. It reads the ultrasonic sensor every 60 ms. The IMU is read on every pass of the loop. The states and their constants are described at the top of [main/src/fsm.h](main/src/fsm.h).

## Code layout

| File | Contents |
| --- | --- |
| [main/main.ino](main/main.ino) | Start-up, run timer, main loop |
| [main/fsm.cpp](main/fsm.cpp) | Move / Turn state machine: opening detection, braking, the 180° turn, fan settings per leg |
| [main/steering.cpp](main/steering.cpp) | Servo control: IR balance, wall follow, heading hold, and turning to a heading |
| [main/imu.cpp](main/imu.cpp) | MPU6050 driver over TWI, yaw integration, acceleration peaks |
| [main/infrared.cpp](main/infrared.cpp) | IR distance with filtering |
| [main/ultrasonic.cpp](main/ultrasonic.cpp) | Ultrasonic distance |
| [main/timer.cpp](main/timer.cpp) | Timer0/1/2 setup, `timer_millis()`, `timer_micros()` |
| [main/servo.cpp](main/servo.cpp), [main/pwm.cpp](main/pwm.cpp), [main/util.cpp](main/util.cpp) | Servo angle, fan duty cycle, ADC read |

Tuning constants are in the headers under [main/src/](main/src/).

## Building

Open `main/main.ino` in the Arduino IDE, select **Arduino Nano** (ATmega328P), and upload. The GitHub workflow in `.github/workflows/` compiles the sketch on every push.
