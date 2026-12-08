# ENGR 290 Autonomous Hovercraft

[![Build](https://github.com/dqwed01/ENGR290/actions/workflows/build.yml/badge.svg)](https://github.com/dqwed01/ENGR290/actions/workflows/build.yml)

Autonomous hovercraft developed for ENGR 290. The course consists of sloped corridors connected by 180° turns around divider walls, with an overhead bar that the hovercraft must stop under. The firmware runs on an Arduino Nano (ATmega328P, 16 MHz) and is written in bare-metal AVR C++. Timers, PWM, ADC and TWI are configured directly through registers rather than through the Arduino libraries.

Our hovercraft placed first in the final competition and was the only one to exit the course. The run took approximately 60 seconds, including the required stop under the overhead bar.

<p align="center">
  <img src="docs/img/competition_room.jpeg" width="420" alt="The competition course seen from the floor above, with teams gathered around it">
  <br><em>The course room at the final competition.</em>
</p>

Design reports: [preliminary design review](docs/reports/PDR%20Report.pdf) · [final design report](docs/reports/Final%20Report.pdf)

## Contents

- [ENGR 290 Autonomous Hovercraft](#engr-290-autonomous-hovercraft)
  - [Contents](#contents)
  - [Competition run](#competition-run)
  - [Hardware](#hardware)
  - [Software](#software)
  - [State machine](#state-machine)
  - [Straight-line control](#straight-line-control)
  - [Opening detection](#opening-detection)
  - [U-turn](#u-turn)
  - [Slope](#slope)
  - [Bars](#bars)
  - [Sensors](#sensors)
  - [Building](#building)
  - [Repository](#repository)
  - [Team](#team)
  - [License](#license)

## Competition run

Our run at the final competition.

<!-- Paste the video link here: edit this file on github.com, drag the mp4 into the editor,
     and keep the https://github.com/user-attachments/assets/... line it inserts on its own line. -->

## Hardware

<p align="center">
  <img src="docs/img/hovercraft_top_view.png" width="480" alt="The hovercraft on a bench: lift fan in the middle, thrust fan on the steering servo at the front (right), ultrasonic sensor facing up">
  <br><em>The hovercraft: lift fan in the middle, thrust fan on the steering servo at the front (right).</em>
</p>

| Part | Pins | Driven by |
| --- | --- | --- |
| Lift fan | PD6 (OC0A) | Timer0 phase-correct PWM, 122.5 Hz |
| Thrust fan, at the front on the steering servo | PD5 (OC0B) | Timer0 phase-correct PWM, 122.5 Hz |
| Steering servo | PB1 (OC1A) | Timer1 fast PWM, 20 ms period, 1.5 ms at center |
| MPU6050 IMU | SDA A4, SCL A5 | TWI at 100 kHz, polled at 100 Hz |
| 2 × Sharp GP2Y0A21 IR, 55° left and right of the nose | ADC0, ADC1 | ADC, external AREF |
| Ultrasonic sensor, facing up | Trig PB4, Echo PB0 | Echo pulse timed on Timer2 |

The thrust fan is mounted on a steering servo at the front of the craft. Deflecting the fan produces both a turning moment and lateral thrust, which affects how the craft moves through turns.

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

The main loop in [`hovercraft.ino`](hovercraft/hovercraft.ino) handles sensor polling and control at three intervals:

- **Every pass:** check for a new IMU sample (100 Hz) and integrate the gyro reading to update yaw.
- **Every 20 ms:** read both IR sensors and run one step of the state machine, which sets both fans and the servo.
- **Every 60 ms:** read the ultrasonic sensor. It can block for up to 5.5 ms, so it runs less often than the control step.

The main loop uses no explicit delays to avoid missing gyro samples. The run ends after 60 s.

All tuning constants are defined in [`src/config.h`](hovercraft/src/config.h), grouped under the same headings as this README.

## State machine

![State machine](docs/img/fsm.svg)

The state machine is implemented in [`src/control/fsm.cpp`](hovercraft/src/control/fsm.cpp). Fan speeds are set on state entry, and transitions are evaluated every 20 ms. Sensor conditions must persist for two consecutive steps (40 ms) to reject isolated noisy readings.

## Straight-line control

![IR balance](docs/img/ir-steering.svg)

During Move, [`steer_update()`](hovercraft/src/control/steering.cpp) selects one of four steering modes and calculates a signed servo deflection (positive to the right). All four modes use yaw-rate damping to limit overshoot due to the low rotational friction of the hovercraft.

| Mode | When | Steers to |
| --- | --- | --- |
| IR balance | Both walls within 45 cm (exit threshold of 55 cm) | Minimize `err = (R − L) / (R + L)`, with damping based on its rate of change |
| Wall follow | Only one nearby wall | Maintain 25 cm clearance while correcting toward the leg heading |
| Heading hold | No nearby wall, or heading error greater than 20° | The leg's heading, from the gyro |
| No centering | The craft hit the outer wall at the end of the last turn | Maintain the leg heading with a small correction away from nearby walls |

**IR balance.** Lateral drift toward a wall and rotation toward that wall produce similar changes in `err`, allowing both to be corrected using the same error term. Without damping on the rate of change of this error, the craft overshot the center of the corridor.

**Leg heading.** The reference heading is initialized from the starting yaw and updated by ±180° at each turn. Gyro drift and initial misalignment can introduce an offset from the corridor heading. After 0.3 s of stable IR balance (centered, with little lateral or rotational motion), the reference is gradually adjusted toward the current yaw, within 15° of the gyro estimate.

**After a turn.** After a U-turn, neither wall is necessarily within 50 cm. Wall follow therefore accepts outer-wall readings up to 85 cm, with the correction toward the wall limited to 15°.

**Outer-wall hit.** Following contact with the outer wall, centering can rotate the craft toward the divider and leave a heading error going into the next turn. Contact is detected when an outer IR reading of 12 cm or less and a lateral acceleration of at least 0.3 g away from the wall occur within 300 ms of each other. Detection is active from 45° before the end of the turn until 4 s into the next leg. If contact is detected, the craft maintains its reference heading for the remainder of the leg. The 0.3 g threshold was estimated rather than measured.

## Opening detection

![IR readings at a left opening](docs/img/opening-detection.svg)

An opening at the end of a divider wall is detected using either of the following conditions:

1. **Change in combined IR distance.** Between parallel walls, lateral movement has relatively little effect on L + R. An opening is detected when the sum exceeds its running average by 15 cm (approximately 1 s time constant). Turn direction is determined by which reading increased the most relative to its own average. Comparing absolute distances would give the wrong direction in some off-center positions.
2. **Absolute distance.** One IR reading exceeds 85 cm while the other still detects a wall.

The combined-distance check is necessary because the IR sensor can still detect the end wall approximately 76 cm away at the divider tip, below the 85 cm threshold. In the practice-run data above, the left IR reading increases from approximately 25 to 55 cm, and the sum crosses the dashed threshold before the reading levels off.

Opening detection is subject to three additional conditions:

- Both IR sensors must detect walls within 50 cm for 1.5 s on the current leg. This prevents another turn from being triggered immediately after passing the divider tip.
- Heading error must be within 30°. At larger angles, a sensor can point down the corridor rather than toward a wall.
- The detected opening must be on the opposite side from the previous turn.

## U-turn

![U-turn](docs/img/u-turn.svg)

1. **Brake.** Both fans are switched off for 0.5 s with the servo at full turn. As the skirt settles (approximately 0.75 s after fan cutoff), friction reduces forward momentum. In testing without this state, the craft hit the end wall about 1 s into the turn.
2. **Advance** (end of an uphill leg only). If the outer IR reading exceeds 20 cm after braking, the craft advances with the servo centered until the reading falls below 20 cm or 3 s elapse, then brakes again. This state is used at most once per turn.
3. **Rotate.** A continuous turn toward the new leg heading (±180°) using proportional heading control and yaw-rate damping (`steer_to_heading()`). An earlier implementation used two 90° turns, but rotation stalled at 90°.

   **Check at 135°.** At this angle, the outer IR sensor points nearly perpendicular to the new corridor's outer wall, giving an approximate wall clearance. Rotation ends at this point:
   - outer IR above 48 cm: the craft has not fully entered the new corridor and proceeds to Cross after stopping.
   - otherwise: the craft is already close to the outer wall. Residual rotation and heading control in Move complete the turn without further lateral thrust toward the wall.

   If the reading is unavailable, Rotate uses a fallback: cut the fans 10° before the target heading and stop once heading error is within 15° and yaw rate is below 40°/s, or after a 5 s timeout.
4. **Stop.** Both fans are switched off for 0.4 s and the servo is centered to reduce residual momentum before the next leg.
5. **Cross** (only after a short turn). Drive 60° off the new leg toward the outer wall until the outer IR reads 45 cm or less, then turn back to the leg's heading with the full turn deflection and hand over to Move.

## Slope

Since the course is sloped and the turns are 180°, successive legs alternate between uphill and downhill travel. Separate fan settings compensate for the slope. Reducing lift increases skirt friction and helps limit speed downhill.

| | Lift | Thrust |
| --- | --- | --- |
| Uphill leg | 90 % | 58 % |
| Downhill leg | 75 % | 18 % |
| Rotate, after an uphill leg | 75 % | 70 % |
| Rotate, after a downhill leg | 68 % | 70 % |

The first leg is uphill. IR balance can maintain the center of the corridor with a heading offset of up to approximately 22° into the slope, so the opening detection threshold allows up to 30° of heading error.

## Bars

**Overhead bar.** Two consecutive readings of 50 cm or less from the upward-facing ultrasonic sensor trigger a 3.5 s stop with both fans off and the servo position unchanged. Detection is enabled in every state because the bar may be located within a turn. The previous state is resumed afterward, preserving progress through Rotate and Cross. The stop is triggered only once per run.

**Floor bar.** A forward deceleration of at least 0.4 g during Move is treated as contact with a floor bar. Both fans are set to 100 % for 2 s to lift the skirt and move over the obstruction. The 0.4 g threshold was estimated rather than measured.

## Sensors

**IR** ([`infrared.cpp`](hovercraft/src/drivers/infrared.cpp)). Each reading uses the median of five consecutive ADC conversions, followed by an exponential moving average (α = 0.3) and a power-law voltage-to-distance conversion. The GP2Y0A21 has an operating range of approximately 10–80 cm. Below 10 cm, the response curve reverses and can produce falsely long readings. Readings below 8 cm are treated as unreliable.

**Ultrasonic** ([`ultrasonic.cpp`](hovercraft/src/drivers/ultrasonic.cpp)). The echo pulse is timed with `timer_micros()` (4 µs resolution) and times out at 60 cm, to avoid waiting for the full 4 m sensor range.

**IMU** ([`imu.cpp`](hovercraft/src/drivers/imu.cpp)). The gyro is configured for ±500°/s since yaw rates during turns reach approximately 235°/s. A 20 Hz low-pass filter attenuates fan vibration. Gyro bias is calculated from 500 samples at startup, and yaw is obtained by integrating the Z-axis gyro readings. Since the IMU is mounted 7 cm behind the center of mass, the accelerometer readings are corrected for rotational acceleration before checking for impacts:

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

Keep the craft stationary at power-up until the fans start. Calibration consists of a 2 s settling period followed by 500 gyro samples at 100 Hz, for a total of approximately 7 s.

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

The [`debug`](../../tree/debug) branch contains the competition firmware (also tagged [`final-comp`](../../tree/final-comp)), together with the development tools: an EEPROM run logger, USB sensor streams, a trim-test mode, and Python scripts to download logs and record streams.

## Team

<table>
  <tr>
    <td align="center" width="160">
      <a href="https://github.com/bryceorchard">
        <img src="https://github.com/bryceorchard.png?size=200" width="100" alt="Bryce Orchard"/><br />
        <sub><b>Bryce Orchard</b></sub>
      </a><br />
      <sub>Navigation firmware · modeling · construction</sub>
    </td>
    <td align="center" width="160">
      <a href="https://github.com/Amayorih">
        <img src="https://github.com/Amayorih.png?size=200" width="100" alt="Elouan Besnier"/><br />
        <sub><b>Elouan Besnier</b></sub>
      </a><br />
      <sub>Hovercraft design · modeling · construction</sub>
    </td>
    <td align="center" width="160">
      <a href="https://github.com/EthanDooh-gif">
        <img src="https://github.com/EthanDooh-gif.png?size=200" width="100" alt="Ethan Ekollo Dooh"/><br />
        <sub><b>Ethan Ekollo Dooh</b></sub>
      </a><br />
      <sub>MATLAB modeling · construction</sub>
    </td>
  </tr>
  <tr>
    <td align="center" width="160">
      <a href="https://github.com/dqwed01">
        <img src="https://github.com/dqwed01.png?size=200" width="100" alt="Minh-Tri Nguyen"/><br />
        <sub><b>Minh-Tri Nguyen</b></sub>
      </a><br />
      <sub>IMU &amp; servo drivers · state machine · reports</sub>
    </td>
    <td align="center" width="160">
      <a href="https://github.com/bluwine">
        <img src="https://github.com/bluwine.png?size=200" width="100" alt="Parsa Morshedlou"/><br />
        <sub><b>Parsa Morshedlou</b></sub>
      </a><br />
      <sub>Sensor drivers · bar detection</sub>
    </td>
    <td align="center" width="160">
      <a href="https://github.com/Radmehr0">
        <img src="https://github.com/Radmehr0.png?size=200" width="100" alt="Radmehr Mahmoudi"/><br />
        <sub><b>Radmehr Mahmoudi</b></sub>
      </a><br />
      <sub>Simulation · reports</sub>
    </td>
  </tr>
</table>

## License

[MIT](LICENSE)
