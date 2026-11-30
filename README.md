# ENGR290

Programming for the Arduino Nano will be done on VSCode and uploaded using Arduino.

## State Machine
![UML diagram](docs/fsm/fsm.svg)

## Build options

Set in [main/src/global.h](main/src/global.h) by commenting `#define` lines in or out.

| Option | Effect |
|---|---|
| `COURSE_TEST` | Course run: go straight and take U-turns ([main/src/fsm.h](main/src/fsm.h)), fans on. Off: sensor mode, fans off, sensors read for the streams and log. |
| `IMU_STREAM` / `IR_STREAM` / `IR_RAW_STREAM` / `US_STREAM` | Add that sensor to the live USB stream, see below. Never blocks the main loop. |
| `EEPROM_LOG` | On-device sensor log, see below. |
| `DEBUG_VERBOSE` | Text prints from every sensor read, steering step and FSM change. Blocking, and not plotter format. |
| `ADC_REF_AREF` | ADC uses the external AREF pin instead of AVCC. Only if something is wired to AREF. |

The build warns about combinations that don't work well, such as blocking prints during `COURSE_TEST`.

## On-device logging

During a run the hovercraft logs the servo angle, yaw and both IR distances (what the steering and turning use) to the Nano's internal EEPROM. The log holds 254 samples spread over `LOG_DURATION_MS` from fan power-up (15 s, so one every 60 ms) in [main/src/logger.h](main/src/logger.h). Acceleration isn't logged; stream it with `IMU_STREAM`. Logging is turned on by `#define EEPROM_LOG` in [main/src/global.h](main/src/global.h). Comment it out and the board boots straight into the main loop with no prompt.

1. **Arm:** connect USB, open the Serial Monitor at 9600 baud, and send `e` at the `log:` boot prompt. Old data is kept until you do this.
2. **Run:** unplug USB and power up on battery. An armed log starts recording when the fans power up (`COURSE_TEST`; at boot in sensor mode) and stops after 15 s or when the power goes off. Plugging in USB on its own doesn't use up an armed log, but with `COURSE_TEST` the fans still start 3 s after boot.
3. **Download:** plug USB back in, open the Serial Monitor, and send `d` within 5 s of the prompt. Or run
   `python3 tools/download_log.py /dev/cu.usbserial-XXXX -o run1.csv` (needs `pip install pyserial`; add `--arm` to set up the next run).

At the prompt, `q` continues booting. When the log isn't armed, the board boots normally after 5 s with no command, so the hovercraft still runs without a laptop attached.

## Live sensor stream

The board sends one line over USB 10 times a second in Arduino Serial Plotter format, with a section for each sensor turned on in [main/src/global.h](main/src/global.h):

| Option | Fields |
|---|---|
| `IMU_STREAM` | `yaw` `roll` `pitch` (deg), `ax` `ay` `az` (g) |
| `IR_STREAM` | `ir1` `ir2` (cm) |
| `IR_RAW_STREAM` | `ir1_raw` `ir2_raw` (cm): IR before the moving average, for tuning the filter |
| `US_STREAM` | `us` (cm) |

Sending never blocks the main loop, but the loop must keep spinning (no `_delay_ms`) or the stream stalls. The 9600-baud link carries about 96 bytes per line at 10 Hz. IMU + IR + US fits; with `IR_RAW_STREAM` on as well the rate drops to about 8 Hz. Failed reads show as -1. `COURSE_TEST` doesn't read the ultrasonic sensor yet, so `us` stays -1 there.

- **Watch:** open the Serial Plotter at 9600 baud. Click legend entries to hide the series you don't need.
- **Record:** close the Serial Monitor/Plotter, then run
  `python3 tools/stream_sensors.py /dev/cu.usbserial-XXXX -o run1.csv` (needs `pip install pyserial`). The CSV columns match the enabled sensors. Ctrl+C stops and saves. Opening the port resets the board, so keep it still for the ~4.5 s gyro calibration.

The stream is independent of `EEPROM_LOG`, which always logs the same fields. The stream needs the cable plugged in, so it's for bench and tethered tests.
