#!/usr/bin/env python3
"""Record the hovercraft's live IMU stream over USB to a CSV.

Needs IMU_STREAM in main/src/global.h. The board sends one line every 100 ms:
    yaw:12.34 roll:-1.23 pitch:0.45 ax:0.012 ay:-0.020 az:1.003
Opening the port resets the Nano, so the first lines arrive after the ~4.5 s
IMU calibration. Keep the craft still until then. Ctrl+C stops and saves.

    pip install pyserial
    python3 tools/stream_imu.py /dev/cu.usbserial-XXXX            # -> imu_<time>.csv
    python3 tools/stream_imu.py /dev/cu.usbserial-XXXX -o run1.csv -q

Close the Arduino Serial Monitor/Plotter first: only one program can hold the port.
"""
import argparse
import sys
import time

import serial

BAUD = 9600
FIELDS = ["yaw", "roll", "pitch", "ax", "ay", "az"]
HEADER = "t_s,yaw_deg,roll_deg,pitch_deg,ax_g,ay_g,az_g"


def parse(line):
    """'yaw:1 roll:2 ...' -> list of FIELDS values, or None for any other line."""
    values = {}
    for pair in line.split():
        label, sep, value = pair.partition(":")
        if not sep:
            return None
        try:
            values[label] = float(value)
        except ValueError:
            return None
    if any(f not in values for f in FIELDS):
        return None
    return [values[f] for f in FIELDS]


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("port", help="serial port, e.g. /dev/cu.usbserial-1410 or COM3")
    parser.add_argument("-o", "--output", help="CSV file to write (default: imu_<time>.csv)")
    parser.add_argument("-q", "--quiet", action="store_true", help="don't echo samples")
    args = parser.parse_args()
    output = args.output or time.strftime("imu_%Y%m%d_%H%M%S.csv")

    count = 0
    with serial.Serial(args.port, BAUD, timeout=1) as port, \
            open(output, "w", newline="") as f:
        f.write(HEADER + "\n")
        print(f"Recording to {output}. Ctrl+C to stop.", file=sys.stderr)
        t0 = None
        try:
            while True:
                raw = port.readline()
                if not raw:
                    continue
                line = raw.decode("ascii", errors="replace").strip()
                row = parse(line)
                if row is None:
                    # Boot messages, debug prints, half lines after the reset
                    if line:
                        print("  " + line, file=sys.stderr)
                    continue
                now = time.monotonic()
                if t0 is None:
                    t0 = now
                f.write(f"{now - t0:.3f}," + ",".join(f"{v:g}" for v in row) + "\n")
                f.flush()  # keep what's recorded if the cable is pulled
                count += 1
                if not args.quiet:
                    print(f"{now - t0:7.2f}s  " + "  ".join(
                        f"{name}={v:8.3f}" for name, v in zip(FIELDS, row)))
        except KeyboardInterrupt:
            pass
        except serial.SerialException as e:
            print(f"Serial error: {e}", file=sys.stderr)

    print(f"Saved {count} samples to {output}", file=sys.stderr)


if __name__ == "__main__":
    main()
