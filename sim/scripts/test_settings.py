# SPDX-License-Identifier: GPL-2.0-only
# Copyright (c) 2026 Riley Porter
"""Settings sidecar integration: runtime state, ordered changes, and unchanged main output."""
import json
import os
from pathlib import Path
import subprocess
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]
SIM = Path(os.environ.get("G2CORE_SIM", ROOT / "build/g2core-sim"))


@unittest.skipUnless(SIM.exists(), "build the simulator with make first")
class SettingsTest(unittest.TestCase):
    def run_program(self, text, sidecar):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            program, output, settings = (root / p for p in ("test.gcode", "out.jsonl", "settings.jsonl"))
            program.write_text(text)
            command = [str(SIM), str(program), "--setup", str(ROOT / "corpus/_setup.gcode"), "--out", str(output)]
            if sidecar:
                command += ["--meta", str(settings)]
            subprocess.run(command, check=True, capture_output=True)
            records = [json.loads(line) for line in output.read_text().splitlines()]
            metadata = [json.loads(line) for line in settings.read_text().splitlines()] if sidecar else []
            return output.read_bytes(), records, metadata

    def test_main_recording_unchanged(self):
        text = "G21 G90\nG1 X1 F333\nM2\n"
        without, _, _ = self.run_program(text, False)
        with_sidecar, records, metadata = self.run_program(text, True)
        settings = [r for r in metadata if r["t"] == "settings"]
        self.assertEqual(without, with_sidecar)
        self.assertEqual(len(settings), 1)
        first_segment = next(i for i, r in enumerate(records) if r["t"] == "seg")
        self.assertLessEqual(settings[0]["before_record"], first_segment)
        self.assertEqual(settings[0]["jt"], 0.75)
        self.assertEqual(settings[0]["axes"][0]["jerk_max"], 1000)
        self.assertEqual(settings[0]["motors"][0]["axis"], 0)
        self.assertEqual(settings[0]["motors"][0]["steps_per_unit"], 1280)

    def test_group_text_and_same_tick_changes(self):
        text = '{xjm:250}\n{x:{jm:500}}\n$jt=1.5\n$1tr=2.5\n$1ma=1\nG1 Y1 F100\nM2\n'
        _, records, metadata = self.run_program(text, True)
        settings = [r for r in metadata if r["t"] == "settings"]
        self.assertEqual([s["axes"][0]["jerk_max"] for s in settings[:3]], [1000, 250, 500])
        self.assertEqual(settings[-1]["jt"], 1.5)
        self.assertEqual(settings[-1]["motors"][0]["steps_per_unit"], 640)
        self.assertEqual(settings[-1]["motors"][0]["axis"], 1)
        keys = [(s["k"], s["before_record"]) for s in settings]
        self.assertEqual(keys, sorted(keys))
        self.assertEqual(len(keys), len(set(keys)))
        self.assertTrue(any(a[0] == b[0] for a, b in zip(keys, keys[1:])))
        for s in settings:
            self.assertLessEqual(s["k"], records[s["before_record"]]["k"])


if __name__ == "__main__":
    unittest.main()
