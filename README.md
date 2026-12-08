# ENGR 290 Autonomous Hovercraft: debug branch

This branch holds the firmware exactly as it ran at the final competition, where the hovercraft placed first. It also has the tools used to develop and tune it: an on-device run log, live USB sensor streams, a servo trim test and Python scripts to record their data. The commit that ran is tagged [`final-comp`](../../tree/final-comp).

For how the hovercraft works (state machine, steering, opening detection, U-turn, slope and bars), read the README on [`main`](../../tree/main). `main` has the same course behavior in a reorganized layout, with every tuning constant in one file and none of the tools below.

## Contents

- [How this branch differs from main](#how-this-branch-differs-from-main)
- [Build options](#build-options)
- [Start-up and calibration](#start-up-and-calibration)
- [On-device run log](#on-device-run-log)
- [Live sensor stream](#live-sensor-stream)
- [Servo trim test](#servo-trim-test)
- [Building](#building)
- [Repository layout](#repository-layout)

## How this branch differs from main

| | `debug` | `main` |
| --- | --- | --- |
| Sketch | [`main/main.ino`](main/main.ino), modules side by side in `main/` | `hovercraft/hovercraft.ino`, split into `control/` and `drivers/` |
| Tuning constants | In each module's header: [`fsm.h`](main/src/fsm.h), [`steering.h`](main/src/steering.h), [`main.ino`](main/main.ino) | All in `hovercraft/src/config.h` |
| Build options | [`main/src/global.h`](main/src/global.h) | None |
| Debugging | EEPROM log, USB streams, trim test, verbose prints | None |
| Size | 19,962 B flash, 516 B RAM | 13,260 B flash, 193 B RAM |

The course behavior is the same on both branches: fed the same simulated sensor data, the state machine and steering on `main` give the same servo angle and fan duties as this branch at every 20 ms step.

## Build options

Set in [`main/src/global.h`](main/src/global.h) by commenting `#define` lines in or out. As committed, `COURSE_TEST` and `ADC_REF_AREF` are on and everything else is off: the configuration that ran at the competition.

| Option | Effect |
| --- | --- |
| `COURSE_TEST` | Course run: fans on, the state machine drives the craft. Off: sensor mode, fans off, sensors read for the stream and log. |
| `TRIM_TEST` | With `COURSE_TEST`: fixed fans, servo held at trim, no steering. See [Servo trim test](#servo-trim-test). |
| `IMU_STREAM`, `IR_STREAM`, `IR_RAW_STREAM`, `US_STREAM` | Add that sensor to the live USB stream. See [Live sensor stream](#live-sensor-stream). |
| `EEPROM_LOG` | Record a run to the Nano's EEPROM. See [On-device run log](#on-device-run-log). |
| `DEBUG_VERBOSE` | Text prints from every sensor read, steering step and state change. They block, so steering reacts slowly with `COURSE_TEST`. |
| `ADC_REF_AREF` | ADC uses the external AREF pin. Off: AVCC. |

The build warns about combinations that don't work well and stops on `TRIM_TEST` without `COURSE_TEST`.

## Start-up and calibration

Keep the craft still from power-up until the fans start. The IMU waits 2 s, then averages 500 gyro samples at 100 Hz for the bias, about 7 s in all. With `COURSE_TEST` the fans start as soon as calibration ends, and the run stops after 60 s. With `EEPROM_LOG` on, the boot prompt below comes first.

## On-device run log

`EEPROM_LOG` records the servo angle, yaw and both IR distances (what the steering and turns use) to the Nano's 1 KB EEPROM, one byte each. That's 254 samples over the first 15 s of the run, one every 60 ms ([`logger.h`](main/src/logger.h)). EEPROM survives power-off and re-flashing, and a log that isn't armed is never overwritten, so plugging in to download can't destroy a run.

1. **Arm.** Connect USB, open the Serial Monitor at 9600 baud and send `e` at the `log:` boot prompt.
2. **Run.** Unplug USB and power up on battery. Recording starts when the fans start (at boot in sensor mode) and stops after 15 s or at power-off.
3. **Download.** Plug USB back in and send `d` within 5 s of the prompt, or run:

   ```sh
   pip install pyserial
   python3 tools/download_log.py /dev/cu.usbserial-XXXX -o run1.csv --arm
   ```

   `--arm` erases and arms the log for the next run after a successful download. The CSV columns are `t_ms, servo_deg, yaw_deg, ir1_cm, ir2_cm`; `ir1` is the left IR and `ir2` the right.

At the prompt, `q` continues booting. With no command, the board boots normally after 5 s, so the craft still runs without a laptop.

## Live sensor stream

Each `*_STREAM` option adds a section to one line sent over USB 10 times a second, in Arduino Serial Plotter format. Sending never blocks the main loop.

| Option | Fields |
| --- | --- |
| `IMU_STREAM` | `yaw`, `roll`, `pitch` (deg); `ax`, `ay`, `az` (g) |
| `IR_STREAM` | `ir1`, `ir2` (cm) |
| `IR_RAW_STREAM` | `ir1_raw`, `ir2_raw` (cm): before the moving average, for tuning the filter |
| `US_STREAM` | `us` (cm) |

Failed reads show as -1. At 9600 baud, IMU + IR + US fits in 10 Hz; adding `IR_RAW_STREAM` drops it to about 8 Hz. In a course run the ultrasonic sensor is read every 60 ms.

- **Watch:** open the Serial Plotter at 9600 baud and click legend entries to hide series.
- **Record:** close the Serial Monitor and Plotter, then run:

  ```sh
  python3 tools/stream_sensors.py /dev/cu.usbserial-XXXX -o run1.csv
  ```

  The CSV columns follow the enabled sensors. Ctrl+C stops and saves. Opening the port resets the board, so keep it still through calibration.

The stream needs the cable, so it's for bench and tethered tests. Use the EEPROM log for runs on battery.

## Servo trim test

`TRIM_TEST` (with `COURSE_TEST`) runs the normal start-up, then holds the lift fan, the straight-line thrust and the servo at `STEER_TRIM_DEG` for the whole run, with no steering. Run it on open floor with `EEPROM_LOG` on and read the logged yaw: if it falls (turning right), lower `STEER_TRIM_DEG` in [`steering.h`](main/src/steering.h); if it rises, raise it.

## Building

Open `main/main.ino` in the Arduino IDE with board **Arduino Nano**, processor **ATmega328P**. Or, with arduino-cli:

```sh
arduino-cli compile -b arduino:avr:nano:cpu=atmega328 main
arduino-cli upload -b arduino:avr:nano:cpu=atmega328 -p /dev/cu.usbserial-XXXX main
```

Boards with the old bootloader need `cpu=atmega328old`.

## Repository layout

```text
main/
  main.ino              main loop, build-option checks
  *.cpp                 modules: fsm, steering, imu, infrared, ultrasonic, servo, pwm, timer, uart, logger
  src/
    global.h            build options
    *.h                 module headers, with each module's tuning constants
tools/
  download_log.py       download the EEPROM log as CSV
  stream_sensors.py     record the live USB stream as CSV
docs/
  fsm/                  state machine diagram (PlantUML source and SVG)
  avr_reference.h       ATmega328P register docs for editor hover
```
