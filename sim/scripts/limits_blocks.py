# SPDX-License-Identifier: GPL-2.0-only
# Copyright (c) 2026 Riley Porter
"""Block direction from summed step deltas, with a derived f32 quantisation bound.

A block sum telescopes the absolute step endpoints. For motor m, the displacement error
is bounded by half an ulp at each endpoint plus half an ulp of each recorded subtraction.
The latter is conservative even when Sterbenz's lemma makes subtraction exact. Metadata's
absolute position seeds the running sum at each block (encoder resynchronisation can reset
that origin); no planner direction or speed participates in the estimate or its uncertainty.

Convert motor errors to axis units E, set R=||E||, L=||measured displacement||. Triangle
inequality gives true length >= L-R; each normalized component's error is at most
(E_i + |u_i| R)/(L-R), capped at 2. If L<=R the direction is unresolved (error=2).
Velocity-step uncertainty is |v_before|*error_before + |v_after|*error_after. We retain
0.01 units/min separately for velocity endpoint rounding. Planner-unit disagreement beyond
this uncertainty is reported, not used to adjust the bound or suppress violations.

Block identities are checked independently in velocity units. Per-segment direction noise
above its own step-rounding uncertainty and the existing 0.01 speed allowance is counted.
A guard fails if that excess exceeds 1% of the axis junction bound. This limits each side's
possible contribution from mis-grouping to 1% of the bound (two sides can contribute 2%).
It does not relax check A. The per-segment model omits Cartesian multiply/add rounding
before inverse kinematics; the survey makes that model limitation visible. The block model
is independently checked by D. A second streaming pass avoids retaining every segment of
long blocks; only each block's summed direction and record interval are retained.
"""
import math
import struct

from limits_core import direction, number, bounds, Metadata, records, VELOCITY_TOLERANCE

BLOCK_GUARD_FRACTION = 0.01


def f32(value):
    return struct.unpack("<f", struct.pack("<f", number(value)))[0]


def ulp32(value):
    value = abs(f32(value))
    if value < 2**-126:
        return 2**-149
    return 2.0 ** (math.frexp(value)[1] - 24)


def estimate(steps, start, rounding, settings):
    unit = direction(dict(st=steps), settings)
    displacement = [0.0]*6
    error = [0.0]*6
    for motor, total, origin, subtraction_error in zip(settings["motors"], steps, start, rounding):
        axis = motor["axis"]
        if not 0 <= axis < 6:
            continue
        scale = number(motor["steps_per_unit"])
        displacement[axis] = total / scale
        endpoint_error = (ulp32(origin) + ulp32(origin + total)) / 2
        error[axis] = max(error[axis], (endpoint_error + subtraction_error) / scale)
    length = math.sqrt(sum(v*v for v in displacement))
    radius = math.sqrt(sum(e*e for e in error))
    uncertainty = [min(2.0, (e + abs(u)*radius)/(length-radius)) for e, u in zip(error, unit)] if length > radius else [2.0]*6
    return unit, uncertainty


class Block:
    def __init__(self, item):
        segment, settings, life, planner = item
        self.first = self.last = item
        self.steps = [0.0] * len(segment["st"])
        self.rounding = [0.0] * len(self.steps)
        self.start = [f32(v) for v in planner["position_steps"]]
        self.internal = []
        self.count = self.zero_steps = 0
        self.add(item)

    def accepts(self, item):
        segment, settings, life, planner = item
        _, old_settings, old_life, old_planner = self.last
        return (old_life["state"] == "completed" and life["load_k"] == old_life["end_k"]
                and life["block"] == old_life["block"] and settings == old_settings
                and planner["motion_profile"] == old_planner["motion_profile"])

    def add(self, item):
        segment, settings, life, planner = item
        if self.count:
            before = self.last[0]["v1"]
            if abs(number(segment["v0"]) - number(before)) > VELOCITY_TOLERANCE:
                self.internal.append((life["load_k"], before, segment["v0"]))
            if planner["unit"] != self.first[3]["unit"]:
                raise ValueError("planner unit changed inside a block identity")
        self.last = item
        self.count += 1
        self.zero_steps += not any(segment["st"])
        for motor, value in enumerate(segment["st"]):
            value = f32(value)
            self.steps[motor] += value
            self.rounding[motor] += ulp32(value) / 2

    def apply(self, check):
        first, settings, begin, planner = self.first
        last, _, end, _ = self.last
        unit, uncertainty = estimate(self.steps, self.start, self.rounding, settings)
        check.block_directions.append((begin['record'], end['record'], unit))
        fraction = (end["end_k"] - end["load_k"]) / end["duration_ticks"]
        final_speed = number(last["v0"]) + fraction * (number(last["v1"]) - number(last["v0"]))
        merged = dict(st=self.steps, v0=first["v0"], v1=final_speed)
        life = dict(begin, end_k=end["end_k"], duration_ticks=end["end_k"]-begin["load_k"], state=end["state"])
        uncertain_since = check.uncertain_since
        if uncertain_since is None and check.limit_changes is not None:
            uncertain_since = next((k for k in check.limit_changes if begin['load_k'] <= k <= end['end_k']), None)
        check.segment(merged, settings, life, planner, unit, uncertainty)
        check.segments += self.count - 1
        check.zero_steps += self.zero_steps - int(not any(unit))
        for tick, before, after in self.internal:
            check.internal_jump(tick, before, after, unit, uncertainty, settings, planner, uncertain_since)


def check_block_directions(path, meta_path, blocks):
    """Independent mis-grouping guard; return visible noise counts below its threshold."""
    metadata = Metadata(meta_path)
    count, worst, index = 0, None, 0
    for ordinal, segment in enumerate(records(path)):
        if segment['t'] != 'seg':
            continue
        settings, life, planner = metadata.segment(ordinal)
        while index < len(blocks) and ordinal > blocks[index][1]:
            index += 1
        if index == len(blocks) or ordinal < blocks[index][0] or not any(segment['st']):
            continue
        unit, error = estimate(segment['st'], planner['position_steps'],
                               [ulp32(v)/2 for v in segment['st']], settings)
        speed = max(abs(number(segment['v0'])), abs(number(segment['v1'])))
        limits = bounds(settings, planner['motion_profile'])
        noisy = False
        for axis, (own, summed, uncertainty, bound) in enumerate(zip(unit, blocks[index][2], error, limits)):
            difference = speed*abs(own-summed)
            excess = difference-speed*uncertainty-VELOCITY_TOLERANCE
            if excess <= 0:
                continue
            noisy = True
            entry = dict(tick=segment['k'], axis='XYZABC'[axis], velocity_difference=difference,
                         uncertainty=speed*uncertainty, excess=excess, guard_limit=BLOCK_GUARD_FRACTION*bound)
            if worst is None or excess > worst['excess']:
                worst = entry
            if excess > BLOCK_GUARD_FRACTION*bound:
                raise ValueError(f"{path}: step-derived corner inside block {life['block']}: {entry}")
        count += noisy
    metadata.finish()
    return dict(segments=count, worst=worst)
