#!/usr/bin/env python3
"""Download a persistent hovercraft run, leaving the board held with fans off.

No port argument: auto-select a single USB serial device. --list lists ports.
--arm-only explicitly discards an old log and prepares the next battery run.
--arm downloads/saves first, then arms. The script never sends q (run).
"""
import argparse
import csv
import datetime
import json
import os
from pathlib import Path
import re
import sys
import time

BAUD = 9600
BOOT_TIMEOUT_S = 25
ROOT = Path(__file__).resolve().parents[1]


def read_line(port, deadline):
    while time.monotonic() < deadline:
        raw = port.readline()
        if raw:
            return raw.decode("ascii", errors="strict").strip()
    raise TimeoutError("Timed out waiting for the board")


def hold_at_boot(port):
    deadline = time.monotonic() + BOOT_TIMEOUT_S
    last_hold = 0
    while time.monotonic() < deadline:
        # A queued h catches the prompt even after the long gyro calibration.
        if time.monotonic() - last_hold >= 0.5:
            port.write(b"h")
            last_hold = time.monotonic()
        raw = port.readline()
        if not raw:
            continue
        line = raw.decode("ascii", errors="replace").strip()
        if "log: d=dump" in line:
            port.write(b"h")
            return
        if line.startswith("log: armed, recording starts"):
            raise RuntimeError("Legacy firmware bypassed the armed prompt. No commands were sent to start a run. Download an existing log before changing firmware, or use the new logger build.")
    raise TimeoutError("No logger boot prompt. Check the port, close Serial Monitor, and flash the ground-testing firmware with EEPROM_LOG enabled.")


def collect_dump(port):
    metadata, rows, header = [], [], None
    deadline = time.monotonic() + 60
    last_timestamp = -1
    while True:
        line = read_line(port, deadline)
        # Old prompt versions sometimes prepend '> '.
        line = line.removeprefix("> ")
        if line == "# end":
            if header is None:
                raise ValueError("No supported log to download; use --arm-only to prepare a new run")
            declared_count = parse_metadata(metadata).get("samples")
            if declared_count is not None and declared_count != len(rows):
                raise ValueError("Received sample count differs from the board's log header")
            return header, rows, metadata
        if line.startswith("#"):
            metadata.append(line)
            continue
        if header is None:
            if line.startswith("t_ms,"):
                header = next(csv.reader([line]))
            continue
        fields = next(csv.reader([line]))
        if len(fields) != len(header):
            raise ValueError(f"Incomplete/malformed CSV row: {line!r}")
        timestamp = int(fields[0])
        if timestamp < last_timestamp:
            raise ValueError("Log timestamps went backwards; download preserved on the board")
        last_timestamp = timestamp
        rows.append(fields)


def parse_metadata(lines):
    result = {"device_headers": lines}
    for line in lines:
        version = re.search(r"hovercraft log v(\d+)", line)
        if version:
            result["log_version"] = int(version.group(1))
        for key, value in re.findall(r"([a-z_]+)=([^,\s]+)", line):
            result[key] = int(value) if value.isdecimal() else value
    return result


def save_dump(output, header, rows, lines, video=None, manifest=None):
    output = Path(output)
    sidecar = output.with_suffix(".json")
    if output.exists() or sidecar.exists():
        raise FileExistsError(f"Refusing to overwrite {output} or {sidecar}")
    output.parent.mkdir(parents=True, exist_ok=True)
    meta = parse_metadata(lines)
    meta["downloaded_at"] = datetime.datetime.now().astimezone().isoformat()
    meta["csv"] = output.name
    meta["video"] = str(Path(video).resolve()) if video else None
    meta["video_fan_start_s"] = None  # fill in after locating fan power-up in video
    if manifest:
        saved_build = json.loads(Path(manifest).read_text())
        if saved_build.get("firmware_id") != meta.get("firmware_id"):
            raise ValueError("Manifest firmware_id does not match the recorded run")
        meta["build_manifest"] = saved_build
    # Complete and sync both files before the caller is allowed to arm/erase.
    with output.open("x", newline="") as file:
        writer = csv.writer(file)
        writer.writerow(header)
        writer.writerows(rows)
        file.flush()
        os.fsync(file.fileno())
    with sidecar.open("x") as file:
        json.dump(meta, file, indent=2)
        file.write("\n")
        file.flush()
        os.fsync(file.fileno())
    return sidecar


def arm(port):
    port.write(b"e")
    deadline = time.monotonic() + 5
    while True:
        line = read_line(port, deadline)
        if "log: erased and armed" in line:
            print(line)
            return


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("port", nargs="?", help="e.g. /dev/ttyUSB0, /dev/cu.usbserial-... or COM3")
    parser.add_argument("--list", action="store_true", help="list ports without opening any")
    parser.add_argument("-o", "--output", help="CSV path; default runs/run_TIMESTAMP.csv")
    actions = parser.add_mutually_exclusive_group()
    actions.add_argument("--arm", action="store_true", help="arm only after saving CSV and metadata")
    actions.add_argument("--arm-only", action="store_true", help="explicitly erase/arm without downloading")
    parser.add_argument("--video", help="video filename to associate with this run")
    parser.add_argument("--manifest", help="build manifest for the firmware actually flashed")
    args = parser.parse_args()
    try:
        import serial
        from serial.tools import list_ports
    except ImportError:
        parser.exit(1, "Install pyserial: python3 -m pip install pyserial (or use .venv/bin/python)\n")
    ports = list(list_ports.comports())
    if args.list:
        for port in ports:
            print(f"{port.device}: {port.description}")
        if not ports:
            print("No serial ports found.")
        return
    if not args.port:
        usb_ports = [p for p in ports if p.vid is not None]
        if len(usb_ports) != 1:
            parser.error("Specify a port; --list shows the available devices")
        args.port = usb_ports[0].device
    output = args.output or str(ROOT / "runs" / time.strftime("run_%Y%m%d_%H%M%S.csv"))
    if not args.arm_only and (Path(output).exists() or Path(output).with_suffix(".json").exists()):
        parser.error("Output already exists; choose a new run filename")
    try:
        with serial.Serial(args.port, BAUD, timeout=0.1, write_timeout=2) as port:
            print(f"Waiting for {args.port}; keep the craft still during calibration...")
            hold_at_boot(port)
            if args.arm_only:
                arm(port)
            else:
                port.write(b"d")
                header, rows, metadata = collect_dump(port)
                sidecar = save_dump(output, header, rows, metadata, args.video, args.manifest)
                print(f"Saved {len(rows)} samples: {output}\nMetadata: {sidecar}")
                if args.arm:
                    arm(port)
            print("Board remains at the prompt with fans off. Power-cycle on battery for the next run.")
    except (OSError, ValueError, RuntimeError, TimeoutError, UnicodeError, serial.SerialException) as error:
        parser.exit(1, f"{error}\nNo run command was sent. If arming timed out, it may have taken effect; check status before another test.\n")


if __name__ == "__main__":
    main()
