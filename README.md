# ENGR290

Programming for the Arduino Nano will be done on VSCode and uploaded using Arduino.

## State Machine
![UML diagram](docs/fsm/fsm.svg)

## On-device logging

During a run the hovercraft logs yaw, ax/ay/az, both IR distances, and the ultrasonic distance to the Nano's internal EEPROM. The log holds 145 samples, one every `LOG_PERIOD_MS` (400 ms, so about 58 s) in [main/src/logger.h](main/src/logger.h). Roll and pitch aren't stored because they can be calculated from the logged acceleration. Logging is turned on by `#define LOGGING` in [main/src/global.h](main/src/global.h). Comment it out and the board boots straight into the main loop with no prompt.

1. **Arm:** connect USB, open the Serial Monitor at 9600 baud, and send `e` at the `log:` boot prompt. Old data is kept until you do this.
2. **Run:** unplug USB and power up on battery. An armed log starts recording at boot and stops when it's full or the power goes off.
3. **Download:** plug USB back in, open the Serial Monitor, and send `d` within 5 s of the prompt. Or run
   `python3 tools/download_log.py /dev/cu.usbserial-XXXX -o run1.csv` (needs `pip install pyserial`; add `--arm` to set up the next run).

At the prompt, `q` continues booting. When the log isn't armed, the board boots normally after 5 s with no command, so the hovercraft still runs without a laptop attached.

## Live IMU stream

With `#define IMU_STREAM` in [main/src/global.h](main/src/global.h), the board sends yaw, roll, pitch and ax/ay/az over USB 10 times a second, in Arduino Serial Plotter format (`yaw:12.34 roll:-1.23 ...`). Sending never blocks the main loop, but the loop must keep spinning (no `_delay_ms`) or the stream stalls.

- **Watch:** open the Serial Plotter at 9600 baud. Yaw is in degrees and acceleration in g, so click legend entries to hide the series you don't need.
- **Record:** close the Serial Monitor/Plotter, then run
  `python3 tools/stream_imu.py /dev/cu.usbserial-XXXX -o run1.csv` (needs `pip install pyserial`). Ctrl+C stops and saves. Opening the port resets the board, so keep it still for the ~4.5 s gyro calibration.

It can run alongside `LOGGING`, but the cable has to stay plugged in, so it's for bench and tethered tests.
