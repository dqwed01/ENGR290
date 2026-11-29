#!/usr/bin/env python3
"""Record the hovercraft's live sensor stream over USB to a CSV.

Needs at least one of IMU_STREAM / IR_STREAM / IR_RAW_STREAM / US_STREAM in
main/src/global.h. The board sends one line every 100 ms with a section per
enabled sensor:
    yaw:12.34 roll:-1.23 pitch:0.45 ax:0.012 ay:-0.020 az:1.003 ir1:31.20 ir2:29.85 ir1_raw:30.10 ir2_raw:31.42 us:42.10
The CSV columns follow whatever the first complete line contains. Opening the
port resets the Nano, so the first lines arrive after the ~4.5 s IMU
calibration. Keep the craft still until then. Ctrl+C stops and saves.

    pip install pyserial
    python3 tools/stream_sensors.py /dev/cu.usbserial-XXXX            # -> stream_<time>.csv
    python3 tools/stream_sensors.py /dev/cu.usbserial-XXXX -o run1.csv -q

Close the Arduino Serial Monitor/Plotter first: only one program can hold the port.
"""
import argparse
import sys
import time

import serial

BAUD = 9600
# Units for the CSV header, by stream label
UNITS = {"yaw": "deg", "roll": "deg", "pitch": "deg",
         "ax": "g", "ay": "g", "az": "g",
         "ir1": "cm", "ir2": "cm", "ir1_raw": "cm", "ir2_raw": "cm", "us": "cm"}


def parse(line):
    """'yaw:1 roll:2 ...' -> {label: value}, or None for any other line."""
    values = {}
    for pair in line.split():
        label, sep, value = pair.partition(":")
        if not sep or not label:
            return None
        try:
            values[label] = float(value)
        except ValueError:
            return None
    return values or None


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("port", help="serial port, e.g. /dev/cu.usbserial-1410 or COM3")
    parser.add_argument("-o", "--output", help="CSV file to write (default: stream_<time>.csv)")
    parser.add_argument("-q", "--quiet", action="store_true", help="don't echo samples")
    args = parser.parse_args()
    output = args.output or time.strftime("stream_%Y%m%d_%H%M%S.csv")

    count = 0
    labels = None
    with serial.Serial(args.port, BAUD, timeout=1) as port, \
            open(output, "w", newline="") as f:
        print(f"Recording to {output}. Ctrl+C to stop.", file=sys.stderr)
        t0 = None
        try:
            while True:
                raw = port.readline()
                if not raw:
                    continue
                line = raw.decode("ascii", errors="replace").strip()
                values = parse(line)
                if values is None:
                    # Boot messages, verbose prints, half lines after the reset
                    if line:
                        print("  " + line, file=sys.stderr)
                    continue
                if labels is None:
                    # The first lines after a reset can be cut off, so wait for
                    # one that starts where a full line starts
                    if not line.startswith(("yaw:", "ir1:", "ir1_raw:", "us:")):
                        continue
                    labels = list(values)
                    f.write("t_s," + ",".join(
                        f"{name}_{UNITS[name]}" if name in UNITS else name for name in labels) + "\n")
                    print("Columns: " + ", ".join(labels), file=sys.stderr)
                if list(values) != labels:
                    print("  (skipped, different fields) " + line, file=sys.stderr)
                    continue
                now = time.monotonic()
                if t0 is None:
                    t0 = now
                f.write(f"{now - t0:.3f}," + ",".join(f"{values[n]:g}" for n in labels) + "\n")
                f.flush()  # keep what's recorded if the cable is pulled
                count += 1
                if not args.quiet:
                    print(f"{now - t0:7.2f}s  " + "  ".join(
                        f"{n}={values[n]:8.3f}" for n in labels))
        except KeyboardInterrupt:
            pass
        except serial.SerialException as e:
            print(f"Serial error: {e}", file=sys.stderr)

    print(f"Saved {count} samples to {output}", file=sys.stderr)


if __name__ == "__main__":
    main()
