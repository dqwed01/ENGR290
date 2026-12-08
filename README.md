# ENGR290

Arduino Nano hovercraft firmware for the `for-show` branch. The controller remains split into the sketch, sensor drivers, steering, state machine, and peripheral modules under `main/`.

## Operation

Keep the craft still during IMU initialization: a two-second settling delay followed by about five seconds of gyro calibration. Once initialization finishes, the controller waits three seconds, then runs for 60 seconds before stopping both fans and centering the servo at its configured trim.

Infrared sensors and the IMU guide straight legs and U-turns. The ultrasonic sensor reads every 100 ms; the first valid overhead reading at or below 35 cm stops both fans for two seconds, then resumes the run. Sensors continue updating during that pause.

There is no serial command prompt or hold at startup. Applying power or resetting the board starts the sequence automatically, including when connected over USB.

## Build and upload

Open `main/main.ino` in Arduino IDE, select **Arduino Nano / ATmega328P**, and upload to the connected board.

To compile without opening or flashing the board, install Arduino AVR Boards and run:

```sh
python3 tools/build_firmware.py
```

The script creates `build/firmware/main.hex`, a source snapshot, and `manifest.json` with the source hash, checkout, and parameter headers. Use `--toolchain /path/to/bin` to select another AVR compiler installation.

## Parameters

- [main/main.ino](main/main.ino): startup delay, run duration, and bar-stop duration.
- [main/src/fsm.h](main/src/fsm.h): fan duties, turn thresholds, and manoeuvre timing.
- [main/src/steering.h](main/src/steering.h): servo trim, steering gains, and angle limits.
- [main/src/ultrasonic.h](main/src/ultrasonic.h): bar height and ultrasonic sampling settings.
- [main/src/global.h](main/src/global.h): ADC reference selection; the current configuration uses the external AREF connection.
- [main/src/pins.h](main/src/pins.h): sensor, servo, and fan connections.

## State machine

![UML diagram](docs/fsm/fsm.svg)
