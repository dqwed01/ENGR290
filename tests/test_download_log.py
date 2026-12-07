import importlib.util
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

SPEC = importlib.util.spec_from_file_location("download_log", Path(__file__).parents[1] / "tools/download_log.py")
log = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(log)


class Port:
    def __init__(self, lines):
        self.lines = iter(lines)
        self.writes = []

    def readline(self):
        return (next(self.lines) + "\r\n").encode()

    def write(self, data):
        self.writes.append(data)


class DownloadTests(unittest.TestCase):
    def test_dump_and_metadata(self):
        port = Port(["log: held", "# hovercraft log v4", "# firmware_id=1,run_id=7,samples=2",
                     "t_ms,state,ir1_cm", "0,MOVE,", "230,BRAKE,21", "# end"])
        header, rows, meta = log.collect_dump(port)
        self.assertEqual(header, ["t_ms", "state", "ir1_cm"])
        self.assertEqual(rows[-1], ["230", "BRAKE", "21"])
        self.assertEqual(log.parse_metadata(meta)["run_id"], 7)

    def test_legacy_prompt_and_empty_log(self):
        header, rows, _ = log.collect_dump(Port(["> # hovercraft log v3", "t_ms,servo_deg", "# end"]))
        self.assertEqual(header, ["t_ms", "servo_deg"])
        self.assertEqual(rows, [])

    def test_malformed_and_missing_header_rejected(self):
        for lines in (["# no supported log", "# end"],
                      ["t_ms,state", "10,MOVE,unexpected", "# end"],
                      ["t_ms,state", "100,MOVE", "90,TURN", "# end"]):
            with self.subTest(lines=lines), self.assertRaises(ValueError):
                log.collect_dump(Port(lines))

    def test_save_preserves_metadata_and_refuses_overwrite(self):
        with tempfile.TemporaryDirectory() as directory:
            csv = Path(directory) / "run.csv"
            meta = log.save_dump(csv, ["t_ms", "state"], [["0", "MOVE"]],
                                ["# hovercraft log v4", "# firmware_id=1,run_id=9"], "video.mp4")
            payload = log.json.loads(meta.read_text())
            self.assertEqual(payload["firmware_id"], 1)
            self.assertEqual(payload["run_id"], 9)
            self.assertTrue(payload["video"].endswith("video.mp4"))
            with self.assertRaises(FileExistsError):
                log.save_dump(csv, [], [], [])
            self.assertIn("MOVE", csv.read_text())

    def test_manifest_mismatch_cannot_save_or_arm(self):
        with tempfile.TemporaryDirectory() as directory:
            manifest = Path(directory) / "manifest.json"
            manifest.write_text('{"firmware_id": 2}')
            output = Path(directory) / "run.csv"
            with self.assertRaises(ValueError):
                log.save_dump(output, ["t_ms"], [], ["# firmware_id=1"], manifest=manifest)
            self.assertFalse(output.exists())

    def test_boot_hold_never_sends_run_or_erase(self):
        port = Port(["imu_init: ok", "log: firmware_id=1", "log: d=dump, e=erase+arm, h=hold, q=run"])
        log.hold_at_boot(port)
        self.assertTrue(port.writes)
        self.assertTrue(all(command == b"h" for command in port.writes))

    def test_arm_waits_for_explicit_acknowledgement(self):
        port = Port(["log: held", "log: erased and armed; run_id=2 firmware_id=1"])
        with patch("builtins.print"):
            log.arm(port)
        self.assertEqual(port.writes, [b"e"])


if __name__ == "__main__":
    unittest.main()
