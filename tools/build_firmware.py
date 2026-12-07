#!/usr/bin/env python3
"""Build the register-level Nano firmware with the installed Arduino AVR tools.

No board is opened or flashed. Outputs: build/firmware-VARIANT/main.hex and
manifest.json (source hash, checkout, build ID and exact parameter headers).
"""
import argparse
import hashlib
import json
import pathlib
import re
import shutil
import subprocess

ROOT = pathlib.Path(__file__).resolve().parents[1]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--variant", choices=("default", "streaming", "sensor", "trim", "no-log", "debug"), default="default")
    parser.add_argument("--toolchain", type=pathlib.Path, help="directory containing avr-g++")
    args = parser.parse_args()
    candidates = sorted((pathlib.Path.home() / ".arduino15/packages/arduino/tools/avr-gcc").glob("*/bin"))
    prefix = args.toolchain or (candidates[-1] if candidates else None)
    if prefix is None or not (prefix / "avr-g++").is_file():
        parser.error("Install Arduino AVR Boards, or supply --toolchain /path/to/bin")
    dest = ROOT / "build" / ("firmware-" + args.variant)
    dest.mkdir(parents=True, exist_ok=True)
    sketch = dest / "main"
    if sketch.exists():
        shutil.rmtree(sketch)
    shutil.copytree(ROOT / "main", sketch)
    header = sketch / "src/global.h"
    content = header.read_text()
    options = {}
    if args.variant == "streaming":
        options = {name: True for name in ("IMU_STREAM", "IR_STREAM", "IR_RAW_STREAM", "US_STREAM")}
    elif args.variant == "sensor":
        options = {"COURSE_TEST": False, "US_STREAM": True}
    elif args.variant == "trim":
        options = {"TRIM_TEST": True}
    elif args.variant == "no-log":
        options = {"EEPROM_LOG": False}
    elif args.variant == "debug":
        options = {"DEBUG_VERBOSE": True}
    for name, enabled in options.items():
        content, n = re.subn(r"^\s*(?://\s*)?#define\s+" + name + r"\b[^\n]*",
                             ("#define " if enabled else "// #define ") + name, content, flags=re.M)
        if n != 1:
            raise ValueError(f"Expected one build option: {name}")
    header.write_text(content)
    sources = sorted(sketch.glob("*.cpp")) + sorted(sketch.glob("*.ino"))
    flags = ["-g", "-Os", "-Wall", "-Wextra", "-std=gnu++11", "-fno-exceptions",
             "-ffunction-sections", "-fdata-sections", "-fno-threadsafe-statics", "-flto",
             "-mmcu=atmega328p", "-DF_CPU=16000000UL"]
    objects = []
    for src in sources:
        obj = dest / (src.name + ".o")
        subprocess.run([str(prefix / "avr-g++"), *flags, "-c", "-x", "c++", str(src), "-o", str(obj)], check=True)
        objects.append(str(obj))
    elf = dest / "main.elf"
    subprocess.run([str(prefix / "avr-g++"), *flags, "-Wl,--gc-sections", "-o", str(elf), *objects, "-lm"], check=True)
    subprocess.run([str(prefix / "avr-objcopy"), "-O", "ihex", "-R", ".eeprom", str(elf), str(dest / "main.hex")], check=True)
    subprocess.run([str(prefix / "avr-size"), "-C", "--mcu=atmega328p", str(elf)], check=True)
    digest = hashlib.sha256()
    for path in sorted(sketch.rglob("*")):
        if path.is_file():
            digest.update(str(path.relative_to(sketch)).encode() + b"\0" + path.read_bytes())
    def git(*args):
        return subprocess.check_output(["git", *args], cwd=ROOT, text=True).strip()
    manifest = {
        "firmware_id": int(re.search(r"#define\s+TEST_BUILD_ID\s+(\d+)", (sketch / "src/logger.h").read_text()).group(1)),
        "variant": args.variant, "source_sha256": digest.hexdigest(),
        "git_commit": git("rev-parse", "HEAD"), "git_branch": git("branch", "--show-current"),
        "git_dirty": bool(git("status", "--porcelain")),
        "parameters": {name: (sketch / "src" / name).read_text() for name in
                       ("global.h", "fsm.h", "steering.h", "ultrasonic.h", "logger.h")},
    }
    (dest / "manifest.json").write_text(json.dumps(manifest, indent=2) + "\n")
    print(f"HEX: {dest / 'main.hex'}\nManifest: {dest / 'manifest.json'}")


if __name__ == "__main__":
    main()
