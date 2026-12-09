# SPDX-License-Identifier: GPL-2.0-only
# Copyright (c) 2026 Riley Porter
"""Reject an unsafe arc before its first chord reaches the planner."""
import json
import os
from pathlib import Path
import subprocess
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]
SIM = Path(os.environ.get("G2CORE_SIM", ROOT / "build/g2core-sim"))


@unittest.skipUnless(SIM.exists(), "build the simulator with make first")
class ArcSoftLimitsTest(unittest.TestCase):
    def run_arc(self, arc, bounds=None, homed="X0 Y0 Z0", enabled=True, plane="G17", before=""):
        limits = {axis: (-10, 10) for axis in "xyz"}
        limits.update(bounds or {})
        text = "G21 G90\n" + plane + "\n"
        for axis, (low, high) in limits.items():
            text += f"{{{axis}tn:{low}}}\n{{{axis}tm:{high}}}\n"
        text += f"{{sl:{int(enabled)}}}\n"
        if homed:
            text += f"G28.3 {homed}\n"
        if before:
            text += f";@700 {before}\n"
        text += f";@800 {arc} F600\n"
        with tempfile.TemporaryDirectory() as tmp:
            program, output = (Path(tmp) / name for name in ("arc.gcode", "out.jsonl"))
            program.write_text(text)
            subprocess.run([str(SIM), str(program), "--setup", str(ROOT / "corpus/_setup.gcode"),
                            "--out", str(output), "--max-seconds", "30"],
                           check=True, capture_output=True, timeout=15)
            records = [json.loads(line) for line in output.read_text().splitlines()]
        statuses = []
        for record in records:
            if record["t"] == "tx":
                reply = json.loads(record["s"])
                if "f" in reply:
                    statuses.append(reply["f"][1])
                if "er" in reply:
                    statuses.append(reply["er"]["st"])
        return records, statuses

    def assert_rejected(self, arc, status, **kwargs):
        records, statuses = self.run_arc(arc, **kwargs)
        self.assertIn(status, statuses)
        self.assertFalse(any(r["t"] == "seg" for r in records), "unsafe arc queued a chord")
        self.assertEqual(next(r["pos"] for r in records if r["t"] == "end"), [0] * 5)

    def assert_allowed(self, arc, **kwargs):
        records, statuses = self.run_arc(arc, **kwargs)
        self.assertTrue(any(r["t"] == "seg" for r in records), statuses)
        self.assertFalse(any(220 <= status <= 233 for status in statuses), statuses)

    def test_full_circle_extrema_in_all_planes(self):
        for plane, axes, offsets in (("G17", "xy", "IJ"), ("G18", "xz", "IK"),
                                     ("G19", "yz", "JK")):
            for axis, offset in zip(axes, offsets):
                for direction in ("G2", "G3"):
                    for sign, status in ((1, 222 + 2 * "xyz".index(axis)),
                                         (-1, 221 + 2 * "xyz".index(axis))):
                        with self.subTest(plane=plane, axis=axis, direction=direction, sign=sign):
                            self.assert_rejected(f"{direction} {offset}{sign * 3} P1", status,
                                                 plane=plane, bounds={axis: (-2, 2)})

    def test_endpoint_and_helix(self):
        self.assert_rejected("G3 X3 Y0 I1.5 J0", 222, bounds={"x": (-2, 2)})
        for plane, offsets, linear in (("G17", "I1 J0", "z"), ("G18", "I1 K0", "y"),
                                       ("G19", "J1 K0", "x")):
            for sign in (-1, 1):
                with self.subTest(plane=plane, sign=sign):
                    self.assert_rejected(f"G2 {offsets} {linear.upper()}{sign * 3} P1",
                                         221 + 2 * "xyz".index(linear) + (sign > 0),
                                         plane=plane, bounds={linear: (-2, 2)})

    def test_slow_path_when_circle_box_crosses_limit(self):
        # Whole-circle bounds are X=[0,6], Y=[-3,3], so neither plane axis
        # can take the box-inside fast path. Only the clockwise quarter fits.
        bounds = {"x": (-1, 4), "y": (-1, 4)}
        self.assert_allowed("G2 X3 Y3 I3 J0", bounds=bounds)
        self.assert_rejected("G3 X3 Y3 I3 J0", 222, bounds=bounds)

    def test_partial_sweep_not_whole_circle(self):
        bounds = {"x": (-1, 4), "y": (-1, 4)}
        # The additional revolution must be checked even with the same safe endpoint.
        self.assert_rejected("G2 X3 Y3 I3 J0 P1", 222, bounds=bounds)
        # Same semicircle endpoints: the sweep direction decides which Y limit is hit.
        self.assert_rejected("G2 X6 Y0 I3 J0", 224, bounds={"y": (-10, 2)})
        self.assert_allowed("G3 X6 Y0 I3 J0", bounds={"y": (-10, 2)})
        self.assert_rejected("G3 X6 Y0 I3 J0", 223, bounds={"y": (-2, 10)})

    def test_disabled_and_unhomed_limits(self):
        for direction in ("G2", "G3"):
            with self.subTest(direction=direction):
                self.assert_allowed(f"{direction} I3 J0 P1", bounds={"x": (-2, 2)}, enabled=False)
                self.assert_allowed(f"{direction} I3 J0 P1", bounds={"x": (-2, 2)}, homed="Y0 Z0")
                self.assert_allowed(f"{direction} I3 J0 P1", bounds={"x": (2, 2)})
                self.assert_rejected(f"{direction} I3 J0 P1", 222,
                                     bounds={"x": (-1000001, 2)})
                self.assert_rejected(f"{direction} I-3 J0 P1", 221,
                                     bounds={"x": (-2, 1000001)})

    def test_machine_coordinates(self):
        bounds = {"x": (-1, 4), "y": (-1, 4)}
        self.assert_allowed("G2 X103 Y103 I3 J0", bounds=bounds, before="G92 X100 Y100")
        self.assert_rejected("G3 X103 Y103 I3 J0", 222, bounds=bounds, before="G92 X100 Y100")
        self.assert_rejected("G2 I3 J0 P1", 222, bounds={"x": (-2, 2)}, before="G90.1")
        self.assert_rejected("G2 I0.118110236 J0 P1", 222,
                             bounds={"x": (-2, 2)}, before="G20")

    def test_fast_path_includes_commanded_endpoint(self):
        # The circle itself fits exactly. A permitted radius discrepancy puts
        # the commanded endpoint outside, so the fast path must not accept it.
        self.assert_rejected("G2 X3 Y3.004 I3 J0", 224, bounds={"y": (-3, 3)})

    def test_boundary_contact_and_radius_format(self):
        self.assert_allowed("G2 I3 J0 P1", bounds={"x": (0, 6), "y": (-3, 3)})
        self.assert_allowed("G3 I3 J0 P2", bounds={"x": (0, 6), "y": (-3, 3)})
        self.assert_rejected("G2 X6 Y0 R3", 224, bounds={"y": (-10, 2)})
        self.assert_allowed("G3 X6 Y0 R3", bounds={"y": (-10, 2)})
        self.assert_allowed("G2 X3 Y3 R3", bounds={"x": (-1, 4), "y": (-1, 4)})
        self.assert_rejected("G2 X3 Y3 R-3", 224, bounds={"y": (-2, 4)})


if __name__ == "__main__":
    unittest.main()
