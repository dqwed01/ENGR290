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

## Ground testing and persistent run logs

Iteration branch: `codex/ground-testing`, based on `turning-logic` at `5a9e66e`. Make future tuning changes here; leave `turning-logic` untouched. `TEST_BUILD_ID` in [main/src/logger.h](main/src/logger.h) identifies the firmware in every saved run. Start at build 1 and increment it whenever code or parameters change. The initial logging build keeps the current turn/steering and uphill/downhill settings.

The classic ATmega328P Nano has [1 KB of EEPROM](https://docs.arduino.cc/resources/datasheets/ATmega328P-datasheet.pdf), which retains a run after power-off. `EEPROM_LOG` is enabled in [main/src/global.h](main/src/global.h). The logger uses 16 header bytes and up to 91 compact records, writes one byte when the EEPROM is ready, and does not print during motion.

The default log covers **60 seconds from fan power-up**: a snapshot every second plus extra snapshots at state changes. Space for the remaining periodic samples and final stop is reserved before admitting extra events. If events exceed the remaining space, the metadata reports `dropped_events`; periodic coverage continues. Each record has its actual timestamp in 10 ms steps, so a delayed loop appears as a gap instead of fabricated samples. Power loss can lose the final in-progress record; already committed records remain available. A log is never automatically overwritten at boot or on a format upgrade. The old four-column-sensor v3 log remains downloadable until explicitly erased/armed.

| CSV field | Meaning / resolution |
|---|---|
| `t_ms` | Time from fan power-up, 10 ms steps; align this with the video |
| `state` | `MOVE`, `BRAKE`, `TURN`, `STOP`, `CROSS`, `ADVANCE`, `BAR`, `DONE`, `TRIM`, `SENSOR` |
| `steer_mode` | 0 = IR balance, 1 = heading hold, 2 = wall follow, 3 = not applicable |
| `servo_deg` | Actual commanded servo angle, 1 degree steps |
| `yaw_deg` | Wrapped -180..180 heading, about 1.4 degree steps |
| `yaw_rate_dps` | Filtered yaw rate, 4 degrees/s steps, capped at +/-508 |
| `ir1_cm`, `ir2_cm`, `us_cm` | Latest control readings, 1 cm steps; blank = missing, US 61 = beyond 60 cm |
| `lift_pwm`, `thrust_pwm` | Actual fan PWM register values, 0..255; duty percent = value * 100 / 255 |
| `imu_fresh` | 1 when a successful IMU sample is less than 100 ms old; 0 means the cached yaw/rate should not be trusted |

Acceleration, roll and pitch are available in the live stream, but omitted from EEPROM to keep full-run coverage. This compact log does not capture high-frequency vibration or every 20 ms steering correction. For a more detailed short test, reduce `RUN_TIME_MS` and `LOG_DURATION_MS` together and shorten `LOG_PERIOD_MS`; the compile-time checks enforce EEPROM capacity.

### First build and test

1. Build this branch using Arduino's **Nano / ATmega328P (new bootloader)** target, or run `python3 tools/build_firmware.py`. The latter uses the installed Arduino AVR compiler and creates `build/firmware-default/main.hex`, a source snapshot, and `manifest.json` containing the source hash, firmware ID and exact parameter headers. It does not flash the board. Keep the manifest for the build actually uploaded.
2. Prepare the download tool once: `python3 -m venv .venv` then `.venv/bin/python -m pip install -r tools/requirements.txt`.
3. With the new firmware uploaded and USB connected, run `.venv/bin/python tools/download_log.py --arm-only`. This **explicitly erases the previous run** and arms the next one. It leaves the board held at the prompt with the fans off. Use `--list` to see ports; a single USB serial device is selected automatically, otherwise supply its port (for example `/dev/ttyUSB0`).
4. Unplug USB, power-cycle on battery, and film the run including fan startup. The board calibrates the IMU, offers a 5 s boot-command window, then waits the existing 3 s before powering the fans. Keep it still during calibration. Recording starts with the fans, not with USB connection. No command is needed on battery.
5. After the run, reconnect USB and use `.venv/bin/python tools/download_log.py -o runs/run001.csv --manifest build/firmware-default/manifest.json`. Close the Arduino Serial Monitor first. The tool holds the boot prompt, downloads the log, and saves both CSV and JSON metadata. `--video /path/to/run001.mp4` associates a video filename. Add `--arm` to erase/arm **only after both files were saved successfully**. It never sends the run command.

At the Serial Monitor prompt (9600 baud), `d` dumps CSV, `e` erases/arms, `h` holds, and `q` continues boot. Every recognized command except `q` keeps the fans off until `q` or a power cycle. Without a command, boot continues after 5 s, including when a log is already armed. Start the downloader promptly after plugging in; the Nano cannot independently distinguish USB power from battery power. An old firmware build may not support this hold behavior; flashing the logging build is required before relying on it.

Pair each video with its CSV/JSON. If fan startup occurs at video time 4.2 s, then log time 2500 ms corresponds to video time 6.7 s. The JSON leaves `video_fan_start_s` empty for that observation. After each run, record the observed issue, change a small number of relevant settings, bump `TEST_BUILD_ID`, keep the new build manifest, and compare the next video/log with the previous run.

### Logging changes to runtime behavior

The latest `turning-logic` already stops both fans once when US detects the bar at 35 cm, then resumes after two seconds. This branch keeps that threshold, duration and one-shot behavior, but measures US in the background every 100 ms and handles the stop with a timer instead of `_delay_ms(2000)`. IMU, IR and logging continue during the stop. The bar action runs only during a course run, so a close object cannot start fans in sensor mode, before the run, or after it ends. The FSM/steering sources and their tuning values are unchanged.

Run `bash tests/run_host_tests.sh` for EEPROM, sensor, main-loop and download-tool regressions. GitHub Actions also runs them alongside the Nano compile check. Additional local builds: `python3 tools/build_firmware.py --variant streaming` (also `sensor`, `trim`, `no-log`, `debug`).

## Live sensor stream

The board sends one line over USB 10 times a second in Arduino Serial Plotter format, with a section for each sensor turned on in [main/src/global.h](main/src/global.h):

| Option | Fields |
|---|---|
| `IMU_STREAM` | `yaw` `roll` `pitch` (deg), `ax` `ay` `az` (g) |
| `IR_STREAM` | `ir1` `ir2` (cm) |
| `IR_RAW_STREAM` | `ir1_raw` `ir2_raw` (cm): IR before the moving average, for tuning the filter |
| `US_STREAM` | `us` (cm) |

Sending never blocks the main loop, but the loop must keep spinning (no `_delay_ms`) or the stream stalls. The 9600-baud link carries about 96 bytes per line at 10 Hz. IMU + IR + US fits; with `IR_RAW_STREAM` on as well the rate drops to about 8 Hz. Failed reads show as -1. US is read in both course and sensor modes; 61 means beyond its 60 cm range.

- **Watch:** open the Serial Plotter at 9600 baud. Click legend entries to hide the series you don't need.
- **Record:** close the Serial Monitor/Plotter, then run
  `python3 tools/stream_sensors.py /dev/cu.usbserial-XXXX -o run1.csv` (needs `pip install pyserial`). The CSV columns match the enabled sensors. Ctrl+C stops and saves. Opening the port resets the board, so keep it still for the ~4.5 s gyro calibration.

The stream is independent of `EEPROM_LOG`, which always logs the same fields. The stream needs the cable plugged in, so it's for bench and tethered tests.
