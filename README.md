# ENGR 290 Autonomous Hovercraft

[![Build](https://github.com/dqwed01/ENGR290/actions/workflows/build.yml/badge.svg)](https://github.com/dqwed01/ENGR290/actions/workflows/build.yml)

Firmware for a hovercraft that runs a walled course on its own: straight corridors joined by 180° turns around divider walls, a sloped floor, and an overhead bar it has to stop under. It runs on an Arduino Nano (ATmega328P, 16 MHz) and is written in bare-metal AVR C++: every peripheral (timers, PWM, ADC, TWI) is set up through its registers, without the Arduino libraries.

**Result:** first place at the final competition. It was the only hovercraft to exit the course, in about 60 s, including the stop under the bar.

<p align="center">
  <img src="docs/img/competition_room.jpeg" width="420" alt="The competition course seen from the floor above, with teams gathered around it">
  <br><em>The course at the final competition.</em>
</p>

Design reports: [preliminary design review](docs/reports/PDR%20Report.pdf) · [final design report](docs/reports/Final%20Report.pdf)

## Contents

- [Hardware](#hardware)
- [Software](#software)
- [State machine](#state-machine)
- [Going straight](#going-straight)
- [Finding the opening](#finding-the-opening)
- [The U-turn](#the-u-turn)
- [Slope](#slope)
- [Bars](#bars)
- [Sensors](#sensors)
- [Building](#building)
- [Repository](#repository)

## Hardware

| Part | Pins | Driven by |
| --- | --- | --- |
| Lift fan | PD6 (OC0A) | Timer0 phase-correct PWM, 122.5 Hz |
| Thrust fan, at the front on the steering servo | PD5 (OC0B) | Timer0 phase-correct PWM, 122.5 Hz |
| Steering servo | PB1 (OC1A) | Timer1 fast PWM, 20 ms period, 1.5 ms at center |
| MPU6050 IMU | SDA A4, SCL A5 | TWI at 100 kHz, polled at 100 Hz |
| 2 × Sharp GP2Y0A21 IR, 55° left and right of the nose | ADC0, ADC1 | ADC, external AREF |
| Ultrasonic sensor, facing up | Trig PB4, Echo PB0 | Echo pulse timed on Timer2 |

The thrust fan swings with the servo, so it both pushes and steers. Because it sits at the front, steering also slides the craft sideways, which matters in the turn.

## Software

```mermaid
flowchart LR
    IR[IR sensors] --> drv_in[drivers]
    US[Ultrasonic] --> drv_in
    IMU[MPU6050] --> drv_in
    drv_in --> fsm[control/fsm]
    fsm <--> steer[control/steering]
    fsm --> drv_out[drivers]
    steer --> drv_out
    drv_out --> fans[Lift + thrust fans]
    drv_out --> servo[Servo]
```

The main loop in [`hovercraft.ino`](hovercraft/hovercraft.ino) runs on three schedules:

- **Every pass:** read the IMU if it has a new sample (100 Hz) and integrate the gyro into the yaw.
- **Every 20 ms:** read both IR sensors and run one step of the state machine, which sets both fans and the servo.
- **Every 60 ms:** read the ultrasonic sensor. It can block for up to 5.5 ms, so it runs less often than the control step.

The loop never waits on a delay, so the yaw integration doesn't miss samples. Everything stops after 60 s.

Every tuning constant is in [`src/config.h`](hovercraft/src/config.h), grouped under the same headings as this README.

## State machine

![State machine](docs/img/fsm.svg)

Code: [`src/control/fsm.cpp`](hovercraft/src/control/fsm.cpp). Each state sets the fans when it's entered, and the transitions are checked every 20 ms. Sensor conditions must hold for 40 ms (two steps), so one noisy reading can't trigger them.

## Going straight

![IR balance](docs/img/ir-steering.svg)

In Move, [`steer_update()`](hovercraft/src/control/steering.cpp) picks one of four modes each step. Each computes a "turn right" amount in servo degrees, and each adds **yaw-rate damping**: a hovercraft has almost no rotational friction, so without it every correction overshoots.

| Mode | When | Steers to |
| --- | --- | --- |
| IR balance | Both walls within 45 cm (stays on until one is over 55 cm) | `err = (R − L) / (R + L)` toward 0, damped on how fast `err` changes (the sideways slide) |
| Wall follow | Only one wall close | 25 cm from that wall, while also steering back to the leg's heading so the craft slides over instead of pointing at the wall |
| Heading hold | No wall close, or more than 20° off the leg's heading | The leg's heading, from the gyro |
| No centering | The craft hit the outer wall at the end of the last turn | The leg's heading, plus a small push off a wall it's nearly touching |

**IR balance.** Drifting toward a wall and turning the nose toward it both change `err` the same way, so one term corrects both. The sideways damping matters because the craft keeps sliding: without it, the craft slid through the center and across the corridor.

**Leg heading.** Each leg's heading starts as the start yaw ± 180° per turn. Gyro drift, or a crooked start, puts that a few degrees off the real corridor. While IR balance is steady (centered, not sliding, not rotating) for 0.3 s, the leg's heading is pulled slowly toward the yaw the craft actually holds, at most 15° from the gyro estimate.

**After a turn.** The 180 often leaves the craft too far from the new leg's outer wall, with no wall within 50 cm. Wall follow then also accepts the outer wall up to 85 cm away, with the pull toward it capped at 15° so the nose doesn't swing too far.

**Outer-wall hit.** If the craft hits the outer wall at the end of a turn, centering from there swings the nose toward the divider, and that yaw carries into the next turn. A hit is the outer IR reading 12 cm or less plus a sideways jolt of 0.3 g or more away from the wall, within 300 ms of each other. It counts from 45° before the end of the turn until 4 s into the new leg. After a hit, the craft holds the leg's heading for the rest of the leg. (The 0.3 g threshold was estimated, not measured.)

## Finding the opening

![IR readings at a left opening](docs/img/opening-detection.svg)

The turn starts when one side of the corridor opens up. Either of two rules detects it:

1. **The sum jumps.** Between two walls, L + R stays about the same wherever the craft sits: moving toward one wall shortens one reading and lengthens the other. At the opening, the open side jumps. When L + R rises 15 cm above its running average (~1 s time constant), that's an opening. The turn goes toward the side that rose more above its own average, not simply the longer side, because when the craft is off center the side that opened can still read shorter.
2. **One side is open.** One IR reads past 85 cm while the other still sees a wall.

Rule 1 exists because at the divider tip the open side still sees the top wall, about 76 cm away, which is under rule 2's 85 cm. The chart shows a real left opening from a practice run: the left IR climbs from about 25 to 55 cm, and the sum crosses the dashed threshold before the left reading levels off.

Three gates keep the check from firing falsely:

- **Both walls first.** No turn until both IRs have read a wall within 50 cm for 1.5 s on the current leg. After a 180, the craft starts past the divider tip, where one side reads open.
- **Roughly straight.** No turn while the yaw is more than 30° off the leg's heading. Crooked, one IR looks down the corridor and reads long.
- **Alternating.** Turns alternate left and right, so an opening on the same side as the last turn is ignored.

## The U-turn

![The U-turn](docs/img/u-turn.svg)

1. **Brake.** Both fans off for 0.5 s, with the servo already at full turn. The craft lands (about 0.75 s from fans off to skirt down) and friction removes the leg's forward speed. Without Brake, that speed carried the craft into the top wall about 1 s into the turn.
2. **Advance** (end of an uphill leg only). If the craft braked short of the top wall (outer IR over 20 cm), it creeps forward with the servo centered until the outer IR reads under 20 cm (or 3 s pass), then brakes again. At most once per turn.
3. **Rotate.** One continuous 180 to the leg's heading ± 180°, with P on the heading error plus yaw-rate damping (`steer_to_heading()`). Two separate 90° turns were tried first, but the spin stalled at 90°.

   **Check at 135°.** At this point the outer IR, 55° off the nose, points almost square at the new leg's outer wall, so it reads the craft's real distance from it. The turn ends here either way:
   - outer IR over 48 cm: the craft is short of the new corridor (over the divider tip). It stops, then crosses.
   - otherwise: it's already near the outer wall, and the front fan would push it further in. It stops now; the leftover spin and Move's heading hold finish the 180.

   If that one reading fails, Rotate falls back to cutting the fans 10° before 180° (the craft keeps spinning after the fans cut), stopping once within 15° and turning slower than 40°/s, or a 5 s timeout.
4. **Stop.** Both fans off for 0.4 s and the servo centered, so the next leg starts from rest instead of with the turn's momentum.
5. **Cross** (only after a short turn). Drive 60° off the new leg toward the outer wall until the outer IR reads 45 cm or less, then turn back to the leg's heading with the full turn deflection and hand over to Move.

## Slope

The floor slopes along the course, so the craft speeds up going downhill and struggles uphill. Every turn is a 180, so legs alternate uphill and downhill, and each direction has its own fan settings. Less lift means more skirt friction, which slows the craft.

| | Lift | Thrust |
| --- | --- | --- |
| Uphill leg | 90 % | 58 % |
| Downhill leg | 75 % | 18 % |
| Rotate, after an uphill leg | 75 % | 70 % |
| Rotate, after a downhill leg | 68 % | 70 % |

The run starts uphill. On the slope, IR balance holds the center with the nose angled up to about 22° into the slope, which is why the opening check allows 30° off the leg's heading.

## Bars

**Overhead bar.** The ultrasonic sensor faces up. Two readings in a row at or under 50 cm mean the craft is under the bar: both fans go off for 3.5 s and the servo stays where it is. Then the state machine resumes whatever state the bar interrupted. The bar can sit where the craft turns, so this works in every state, and Rotate and Cross keep their progress. It happens once per run.

**Floor bar.** A bar on the floor stops the craft dead on a straight. A forward deceleration of 0.4 g or more in Move sets both fans to 100 % for 2 s, so the skirt rides up and the craft pushes over it. (The 0.4 g threshold was estimated, not measured.)

## Sensors

**IR** ([`infrared.cpp`](hovercraft/src/drivers/infrared.cpp)). Each read takes the median of 5 back-to-back ADC conversions to reject spikes, then applies an exponential moving average (α = 0.3) to the raw value, then converts voltage to cm with a power-law fit. The GP2Y0A21 is good for about 10–80 cm. Under about 10 cm its curve folds back and it reads long, so readings under 8 cm are treated as unreliable.

**Ultrasonic** ([`ultrasonic.cpp`](hovercraft/src/drivers/ultrasonic.cpp)). The echo pulse is timed with `timer_micros()` (4 µs resolution) and times out at 60 cm, so a read never waits out the sensor's full 4 m range.

**IMU** ([`imu.cpp`](hovercraft/src/drivers/imu.cpp)). The gyro range is ±500°/s, because the U-turn reaches about 235°/s, too close to the ±250°/s limit. The sensor's 20 Hz low-pass filter removes fan vibration before sampling. At start-up the gyro bias is averaged over 500 samples, and the yaw is the integrated gyro Z. The IMU sits 7 cm behind the center of mass, so while the craft rotates its accelerometer also reads rotation terms. These are removed before the jolt checks:

```text
a_x(cm) = a_x(imu) + r·ω²
a_y(cm) = a_y(imu) − r·α        r = −0.07 m, ω = yaw rate, α = its rate of change
```

## Building

Open `hovercraft/hovercraft.ino` in the Arduino IDE, choose **Arduino Nano** with the **ATmega328P** processor, and upload. Or from the command line:

```sh
arduino-cli compile --fqbn arduino:avr:nano:cpu=atmega328 hovercraft
arduino-cli upload  --fqbn arduino:avr:nano:cpu=atmega328 -p /dev/cu.usbserial-XXXX hovercraft
```

At power-up, keep the craft still until the fans start: the IMU waits 2 s, then averages 500 gyro samples at 100 Hz, about 7 s in all.

## Repository

```text
hovercraft/
  hovercraft.ino        main loop
  src/
    config.h            every tuning constant
    pins.h              wiring
    control/            state machine and steering
    drivers/            fans, servo, timer, ADC, IR, ultrasonic, IMU
docs/
  avr_reference.h       ATmega328P register docs for editor hover (VS Code forcedInclude)
  fsm/                  state machine diagram source (PlantUML)
  img/                  README figures
  reports/              design reports (PDR and final)
```

The [`debug`](../../tree/debug) branch holds the firmware exactly as it ran at the competition (also tagged [`final-comp`](../../tree/final-comp)), together with the development tools: an EEPROM run logger, USB sensor streams, a trim-test mode, and Python scripts to download logs and record streams.

## Team

<!-- TODO: team members and roles -->

## License

[MIT](LICENSE)
