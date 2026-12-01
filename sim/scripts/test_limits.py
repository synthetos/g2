# SPDX-License-Identifier: GPL-2.0-only
# Copyright (c) 2026 Riley Porter
"""Constructed physical examples and honest expected-failure bookkeeping."""
import copy
import math
import unittest

from limits_core import Check, bounds, direction
from limits import compare_known


def settings():
    return dict(jt=0.75, axes=[dict(jerk_max=1000, jerk_high=2000) for _ in range(6)],
                motors=[dict(axis=a, steps_per_unit=10) for a in range(6)])


def feed(check, axis, start_speed, end_speed, tick, cfg=None, profile=0, state="completed", steps=None):
    cfg = cfg or settings()
    travel = [0.0]*6
    travel[abs(axis)] = 10 if axis >= 0 else -10
    if steps is not None:
        travel = steps
    segment = dict(st=travel, v0=start_speed, v1=end_speed)
    life = dict(load_k=tick, end_k=tick + 10, duration_ticks=10, state=state)
    unit = direction(segment, cfg)
    planner = dict(motion_profile=profile, unit=unit)
    check.segment(segment, cfg, life, planner)


class LimitsTest(unittest.TestCase):
    def corner(self, speed, cfg=None):
        check = Check("synthetic")
        feed(check, 0, 0, speed, 0)
        feed(check, 1, speed, 0, 10, cfg)
        check.stop()
        return check.violations

    def test_corner_above_bound(self):
        self.assertEqual(len(self.corner(200)), 2)
        self.assertTrue(all(v["check"] == "A" for v in self.corner(200)))

    def test_corner_at_bound(self):
        self.assertEqual(self.corner(bounds(settings(), 0)[0]), [])

    def test_straight_line(self):
        check = Check("straight")
        feed(check, 0, 0, 200, 0)
        feed(check, 0, 200, 0, 10)
        check.stop()
        self.assertEqual(check.violations, [])

    def test_settings_change_at_boundary(self):
        cfg = settings()
        for axis in cfg["axes"]:
            axis["jerk_max"] = 2000
        self.assertTrue(all(v['check'] == 'I' for v in self.corner(150, cfg)))
        self.assertEqual(len(self.corner(150)), 2)

    def test_limits_change_remains_indeterminate_until_rest(self):
        check = Check('queued_limits')
        cfg = settings()
        cfg['jt'] *= 2
        feed(check, 0, 0, 150, 0)
        feed(check, 1, 150, 150, 10, cfg)
        feed(check, 0, 150, 0, 20, cfg)
        check.stop()
        self.assertEqual(check.indeterminate, 3)
        self.assertTrue(all(v['check'] == 'I' for v in check.violations))
        # After a real stop, the new limit applies and this corner is below it.
        count = len(check.violations)
        feed(check, 0, 0, 150, 40, cfg)
        feed(check, 1, 150, 0, 50, cfg)
        check.stop()
        self.assertEqual(len(check.violations), count)

    def test_zero_steps_cannot_hide_reversal(self):
        check = Check("zero_bridge")
        feed(check, 1, 0, 60, 0)
        feed(check, 1, 60, 60, 10, steps=[0]*6)
        feed(check, -1, 60, 0, 20)
        check.stop()
        self.assertEqual(check.zero_steps, 1)
        self.assertEqual(len(check.violations), 1)
        self.assertEqual(check.violations[0]["step"], 120)
        self.assertEqual(check.violations[0]["check"], "A")

    def test_gap_checks_stop_and_start_separately(self):
        check = Check("gap")
        feed(check, 0, 0, 150, 0)
        feed(check, 1, 150, 0, 30)
        check.stop()
        self.assertEqual([(v["check"], v["phase"]) for v in check.violations], [("C", "stop"), ("C", "start")])

    def test_fast_jerk_uses_outgoing_profile(self):
        check = Check("fast")
        feed(check, 0, 0, 150, 0, profile=1)
        feed(check, 1, 150, 0, 10, profile=0)
        check.stop()
        self.assertEqual(check.violations, [])

    def test_motor_mapping_scale_and_rotary(self):
        cfg = settings()
        cfg["motors"][0] = dict(axis=3, steps_per_unit=20)
        cfg["motors"][3] = dict(axis=0, steps_per_unit=10)
        unit = direction(dict(st=[20, 0, 0, 10, 0, 0]), cfg)
        self.assertAlmostEqual(unit[0], 1/math.sqrt(2))
        self.assertAlmostEqual(unit[3], 1/math.sqrt(2))

    def test_unlisted_and_stale_inside_known_program(self):
        known = self.corner(200)
        self.assertEqual(compare_known(known, known), [])
        new = copy.deepcopy(known[0])
        new["tick"] = 100
        self.assertEqual(compare_known(known + [new], known)[0][0], "ADDED")
        self.assertEqual(compare_known(known[:1], known)[0][0], "REMOVED")
        changed = copy.deepcopy(known)
        changed[0]["step"] = 400
        self.assertEqual(compare_known(changed, known)[0][0], "CHANGED")


if __name__ == "__main__":
    unittest.main()


class KnownEvidence(unittest.TestCase):
    def test_every_field_is_checked(self):
        original = dict(program="p", check="A", tick=1, axis=0, phase="end",
                        step=3., bound=2., uncertainty=.1, planner_step=3., direction_excess=1.)
        for field in ("step", "bound", "uncertainty", "planner_step", "direction_excess"):
            changed = dict(original)
            changed[field] += .01
            self.assertEqual(compare_known([changed], [original])[0][0], "CHANGED")
        self.assertEqual(compare_known([original], [dict(original, finding=41, kind="explanation")]), [])
        changed = dict(original, uncertainty=.10000001)
        self.assertEqual(compare_known([changed], [original]), [])
        del changed["uncertainty"]
        self.assertEqual(compare_known([changed], [original])[0][0], "CHANGED")
