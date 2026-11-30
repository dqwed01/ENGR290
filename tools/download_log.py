#!/usr/bin/env python3
"""Download the hovercraft's on-device sensor log over USB as a CSV.

Opening the serial port resets the Nano. The script waits for the boot
prompt, sends 'd', and saves the CSV. The board then stays at the prompt
with the fans off.

    pip install pyserial
    python3 tools/download_log.py /dev/cu.usbserial-XXXX            # -> log_<time>.csv
    python3 tools/download_log.py /dev/cu.usbserial-XXXX -o run1.csv --arm

--arm erases and arms the log after a successful download, ready for the next run.
"""
import argparse
import sys
import time

import serial

BAUD = 9600
PROMPT = "log: d=dump"
BOOT_TIMEOUT_S = 20  # IMU calibration alone takes ~4.5 s


def read_line(port, deadline):
    while time.monotonic() < deadline:
        raw = port.readline()
        if raw:
            return raw.decode("ascii", errors="replace").rstrip("\r\n")
    raise TimeoutError


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("port", help="serial port, e.g. /dev/cu.usbserial-1410 or COM3")
    parser.add_argument("-o", "--output", help="CSV file to write (default: log_<time>.csv)")
    parser.add_argument("--arm", action="store_true", help="erase and arm the log afterwards")
    args = parser.parse_args()
    output = args.output or time.strftime("log_%Y%m%d_%H%M%S.csv")

    with serial.Serial(args.port, BAUD, timeout=0.5) as port:
        print("Waiting for the board to boot...", file=sys.stderr)
        deadline = time.monotonic() + BOOT_TIMEOUT_S
        try:
            while True:
                line = read_line(port, deadline)
                print("  " + line, file=sys.stderr)
                if line.startswith("log: armed"):
                    sys.exit("The log is armed and empty (it records from the next fan "
                             "power-up), so there's nothing to download.")
                if line.startswith(PROMPT):
                    break
        except TimeoutError:
            sys.exit("No boot prompt. Check the port, and that the logger firmware is flashed.")

        port.write(b"d")
        rows = []
        deadline = time.monotonic() + 60
        try:
            while True:
                line = read_line(port, deadline)
                if line == "# end":
                    break
                if line.startswith("#"):
                    print(line, file=sys.stderr)
                elif line:
                    rows.append(line)
        except TimeoutError:
            sys.exit("Dump didn't finish (no '# end' line); nothing saved.")

        with open(output, "w", newline="") as f:
            f.write("\n".join(rows) + "\n")
        print(f"Saved {len(rows) - 1} samples to {output}", file=sys.stderr)

        if args.arm:
            port.write(b"e")
            print("  " + read_line(port, time.monotonic() + 5), file=sys.stderr)


if __name__ == "__main__":
    main()
