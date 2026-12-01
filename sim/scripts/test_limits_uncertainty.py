# SPDX-License-Identifier: GPL-2.0-only
# Copyright (c) 2026 Riley Porter
"""Quantisation examples constructed by rounding the same absolute-position subtraction as g2core."""
import math
import unittest

from limits_blocks import estimate, f32, ulp32
from limits_core import Check, bounds
from test_limits import settings


def rounded_block(origin, delta, count):
    position = list(map(f32, origin))
    start = position[:]
    steps, rounding = [0.0]*6, [0.0]*6
    for i in range(1, count + 1):
        target = [f32(a + d*i/count) for a, d in zip(origin, delta)]
        travel = [f32(b-a) for a, b in zip(position, target)]
        for axis, value in enumerate(travel):
            steps[axis] += value
            rounding[axis] += ulp32(value)/2
        position = target
    return steps, start, rounding


class UncertaintyTest(unittest.TestCase):
    def test_block_sum_contains_true_direction_after_rounding(self):
        origin = [15948.0, 37.0, 0, 0, 0, 0]
        delta = [1.03, 0.41, 0, 0, 0, 0]
        total, start, rounding = rounded_block(origin, delta, 100)
        unit, error = estimate(total, start, rounding, settings())
        length = math.sqrt(sum(d*d for d in delta))
        for actual, wanted, uncertainty in zip(unit, (d/length for d in delta), error):
            self.assertLessEqual(abs(actual-wanted), uncertainty)
        self.assertLess(max(error), 0.01)

    def test_rounded_corner_at_bound_is_not_a_certain_violation(self):
        cfg = settings()
        speed = bounds(cfg, 0)[0] / math.sqrt(2)
        check = Check("rounded")
        origin = [15948.0, 37.0, 0, 0, 0, 0]
        for index, delta in enumerate(([1.03, 1.03, 0, 0, 0, 0], [1.03, -1.03, 0, 0, 0, 0])):
            total, start, rounding = rounded_block(origin, delta, 100)
            unit, error = estimate(total, start, rounding, cfg)
            true_length = math.sqrt(sum(d*d for d in delta))
            planner = dict(motion_profile=0, unit=[d/true_length for d in delta])
            segment = dict(st=total, v0=0 if index == 0 else speed, v1=speed if index == 0 else 0)
            life = dict(load_k=index*100, end_k=(index+1)*100, duration_ticks=100, state="completed")
            check.segment(segment, cfg, life, planner, unit, error)
            origin = [a+d for a, d in zip(origin, delta)]
        check.stop()
        self.assertEqual(check.violations, [])
        self.assertGreaterEqual(check.within_uncertainty, 1)

    def test_unresolved_direction_is_explicitly_uncertain(self):
        total, start, rounding = rounded_block([2**24]*6, [0.1]*6, 10)
        unit, error = estimate(total, start, rounding, settings())
        self.assertEqual(unit, [0.0]*6)
        self.assertEqual(error, [2.0]*6)


if __name__ == "__main__":
    unittest.main()
