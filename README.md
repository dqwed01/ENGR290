# ENGR290

Programming for the Arduino Nano will be done on VSCode and uploaded using Arduino.

## State Machine
![UML diagram](docs/fsm/fsm.svg)

## Build options

Set in [main/src/global.h](main/src/global.h) by commenting `#define` lines in or out.

| Option | Effect |
|---|---|
| `COURSE_TEST` | Course run: go straight, lower lift for overhead bars, and take U-turns ([main/src/fsm.h](main/src/fsm.h)). Off: sensor mode, fans off, sensors read for the streams and log. |
| `TRIM_TEST` | With `COURSE_TEST`: fixed fans and servo trim, no steering or bar response. US readings are still available. |
| `IMU_STREAM` / `IR_STREAM` / `IR_RAW_STREAM` / `US_STREAM` | Add that sensor to the live USB stream, see below. Never blocks the main loop. |
| `EEPROM_LOG` | On-device sensor log, see below. |
| `DEBUG_VERBOSE` | Text prints from every sensor read, steering step and FSM change. Blocking, and not plotter format. |
| `ADC_REF_AREF` | ADC uses the external AREF pin instead of AVCC. Only if something is wired to AREF. |

The build warns about combinations that don't work well, such as blocking prints during `COURSE_TEST`.

## Ultrasonic sensor and bar clearance

Connect TRIG to **D12 (PB4)** and ECHO to **D8 (PB0)**, with sensor power and a common ground. The sensor must look toward the overhead bar; these thresholds assume that a close return means the bar, rather than an end wall.

Both course and sensor modes take a reading every 100 ms. A pin-change interrupt measures the echo without waiting in the main loop; only the 10 µs trigger pulse blocks. The fan/servo timers and the 20 ms steering schedule are preserved. Enable `US_STREAM` in [main/src/global.h](main/src/global.h) to see `us` over USB: 2–60 cm is a measured distance, **61 means beyond 60 cm**, and **-1 means no response or an echo pin still busy**. The EEPROM log still records servo, yaw and IR only.

In `COURSE_TEST`, the straight-line Move state checks for a bar. Two consecutive **new** readings at or below **30 cm** enter Bar: lift turns off, forward thrust stays at the Move setting, and straight steering continues. Turning waits until bar clearance. Readings at or above **40 cm** count as clear; lift returns only after two clear readings and at least **1 s since the last close or failed reading**. The craft then resumes the same leg with its learned corridor and heading. A missing reading never restores lift. If clearance is not confirmed within **5 s**, both fans stop and stay off until a new run/reset. Ultrasonic readings during Brake/Advance/Rotate/Stop/Cross do not change those states.

These are initial tuning values, not measured course settings. Adjust `FSM_BAR_DETECT_CM`, `FSM_BAR_CLEAR_CM`, `FSM_BAR_HOLD_MS` and `FSM_BAR_TIMEOUT_MS` in [main/src/fsm.h](main/src/fsm.h) for the mounting angle, speed, landing delay and time needed for the rear of the craft to pass. First check the distance stream in sensor mode (`COURSE_TEST` off); then check the lift response with the craft restrained before a course run. `TRIM_TEST` deliberately bypasses bar control.

Host regression tests for echo timing, bar control and the existing turn sequence can be run with `bash tests/run_host_tests.sh` (requires a C++ compiler). GitHub Actions runs them alongside the Nano build when firmware, tests or the workflow change. They simulate inputs and PWM writes; they do not replace the physical clearance check.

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

Sending never blocks the main loop, but the loop must keep spinning (no `_delay_ms`) or the stream stalls. The 9600-baud link carries about 96 bytes per line at 10 Hz. IMU + IR + US fits; with `IR_RAW_STREAM` on as well the rate drops to about 8 Hz. Failed reads show as -1; ultrasonic readings beyond 60 cm show as 61. `US_STREAM` works in course and sensor modes.

- **Watch:** open the Serial Plotter at 9600 baud. Click legend entries to hide the series you don't need.
- **Record:** close the Serial Monitor/Plotter, then run
  `python3 tools/stream_sensors.py /dev/cu.usbserial-XXXX -o run1.csv` (needs `pip install pyserial`). The CSV columns match the enabled sensors. Ctrl+C stops and saves. Opening the port resets the board, so keep it still for the ~4.5 s gyro calibration.

The stream is independent of `EEPROM_LOG`, which always logs the same fields. The stream needs the cable plugged in, so it's for bench and tethered tests.
