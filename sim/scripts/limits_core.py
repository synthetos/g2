# SPDX-License-Identifier: GPL-2.0-only
# Copyright (c) 2026 Riley Porter
"""Recording-only motion invariants; no planner implementation is used to predict motion.

Directions use raw, fractional st divided by configured motor steps/unit, normalized over
XYZ millimetres and ABC degrees exactly as g2core's six-axis path space. Rotary bounds and
velocities are degrees/min, not mm/min. Duplicate moving motors must agree on axis travel.
Zero-step segments bridge adjacent moving segments; they cannot hide a reversal. Dwells,
commands, cancelled segments and hard stops are resolved by actual lifecycle timing, never
by preparation timestamps. Motion profile from metadata selects normal or fast jerk.

The velocity allowance is 0.01 axis units/min for f32 velocity endpoint rounding (finding
40 includes -0.0012). This does NOT cover subtraction of absolute f32 step targets: those
residuals remain visible, with the independent planner-unit diagnostic alongside them.
"""
import gzip
import bisect
import json
import math
from pathlib import Path

VELOCITY_TOLERANCE = 0.01
AXES = "XYZABC"


def records(path):
    """Read one JSON object at a time, including compressed recordings."""
    path = Path(path)
    opener = gzip.open if path.suffix == ".gz" else open
    with opener(path, "rt") as stream:
        for number, line in enumerate(stream, 1):
            try:
                yield json.loads(line)
            except ValueError as exc:
                raise ValueError(f"{path}:{number}: invalid JSON") from exc


def number(value):
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
        raise ValueError(f"expected a finite number, got {value!r}")
    return float(value)


class Metadata:
    """Three independent streaming cursors; lifecycle records follow preparation in time."""
    def __init__(self, path):
        header = next(records(path))
        if header.get("t") != "meta_header" or header.get("version") != 1:
            raise ValueError(f"{path}: unsupported metadata format")
        self.settings = iter(r for r in records(path) if r["t"] == "settings")
        self.next_settings = next(self.settings, None)
        self.current = None
        self.lifecycle = iter(r for r in records(path) if r["t"] == "lifecycle")
        self.planner = iter(r for r in records(path) if r["t"] == "planner")
        self.limit_changes = []
        previous = None
        for snapshot in (r for r in records(path) if r["t"] == "settings"):
            signature = limit_signature(snapshot)
            if previous is not None and signature != previous:
                self.limit_changes.append(snapshot["k"])
            previous = signature

    def segment(self, ordinal):
        while self.next_settings and self.next_settings["before_record"] <= ordinal:
            self.current = self.next_settings
            self.next_settings = next(self.settings, None)
        if self.current is None:
            raise ValueError(f"segment {ordinal}: no settings in force")
        life, planner = next(self.lifecycle, None), next(self.planner, None)
        if life is None or planner is None or life["record"] != ordinal or planner["record"] != ordinal:
            raise ValueError(f"segment {ordinal}: missing, reordered or mismatched metadata")
        if len(planner["unit"]) != 6:
            raise ValueError("planner diagnostic must have six axes")
        planner["unit"] = [number(v) for v in planner["unit"]]
        if planner["motion_profile"] not in (0, 1):
            raise ValueError("unknown motion profile")
        return self.current, life, planner

    def finish(self):
        if next(self.lifecycle, None) is not None or next(self.planner, None) is not None:
            raise ValueError("metadata has extra segments")


def direction(segment, settings):
    displacement = [None] * 6
    if len(segment["st"]) != len(settings["motors"]):
        raise ValueError("motor count differs from settings")
    for steps, motor in zip(segment["st"], settings["motors"]):
        steps = number(steps)
        axis = motor["axis"]
        if not isinstance(axis, int) or not 0 <= axis < 6:
            if steps:
                raise ValueError("unmapped motor has nonzero travel")
            continue
        scale = number(motor["steps_per_unit"])
        if scale <= 0:
            raise ValueError("steps per unit must be positive")
        travel = steps / scale
        if displacement[axis] is not None and not math.isclose(displacement[axis], travel, abs_tol=1e-9):
            raise ValueError("motors mapped to one axis disagree on travel")
        displacement[axis] = travel
    displacement = [v or 0.0 for v in displacement]
    length = math.sqrt(sum(v * v for v in displacement))
    return [v / length for v in displacement] if length else [0.0] * 6


def bounds(settings, profile):
    t = number(settings["jt"]) / 1000
    if t <= 0 or len(settings["axes"]) != 6:
        raise ValueError("invalid junction settings")
    key = "jerk_high" if profile == 1 else "jerk_max"
    result = [math.sqrt(3) / 10 * t * t * number(a[key]) * 1e6 for a in settings["axes"]]
    if min(result) <= 0:
        raise ValueError("jerk bounds must be positive")
    return result


def vector(unit, speed):
    return [u * number(speed) for u in unit]


def limit_signature(settings):
    return (settings["jt"], tuple((a["jerk_max"], a["jerk_high"]) for a in settings["axes"]))


class Check:
    def __init__(self, program, diagnostic=None, limit_changes=None):
        self.program = program
        self.diagnostic = diagnostic
        self.violations = []
        self.block_directions = []
        self.previous = None
        self.uncertain_limits = False
        self.limit_changes = limit_changes
        self.uncertain_since = None
        self.indeterminate = 0
        self.segments = self.zero_steps = self.cancelled = self.within_uncertainty = 0

    def compare(self, before, after, limits, tick, check, phase, planned=None, uncertainty=None):
        uncertainty = uncertainty or [0.0]*6
        for axis, (a, b, bound) in enumerate(zip(before, after, limits)):
            step = abs(b - a)
            if step > bound + uncertainty[axis] + VELOCITY_TOLERANCE:
                entry = dict(program=self.program, check=check, tick=tick, axis=AXES[axis],
                             phase=phase, step=step, bound=bound, uncertainty=uncertainty[axis])
                if planned is not None:
                    entry["planner_step"] = planned[axis]
                    entry["direction_excess"] = step - planned[axis]
                self.violations.append(entry)

    def stop(self):
        if self.previous:
            p = self.previous
            if self.uncertain_limits:
                self.indeterminate_junction(p["end"], p["bounds"], p["end_tick"], "stop")
            else:
                self.compare(p["end"], [0.0]*6, p["bounds"], p["end_tick"], "C", "stop", uncertainty=p["end_error"])
            self.previous = None
        self.uncertain_limits = False
        self.uncertain_since = None

    def indeterminate_junction(self, steps, limits, tick, phase):
        axis = max(range(6), key=lambda a: abs(steps[a])/limits[a])
        self.indeterminate += 1
        self.violations.append(dict(program=self.program, check="I", tick=tick, axis=AXES[axis],
            phase=phase, step=abs(steps[axis]), bound=limits[axis], finding=None,
            kind="limits changed during motion; queued junction limits indeterminate"))

    def segment(self, segment, settings, life, planner, unit=None, unit_error=None):
        self.segments += 1
        unit = direction(segment, settings) if unit is None else unit
        unit_error = unit_error or [0.0]*6
        if life["state"] not in ("completed", "interrupted", "cancelled", "never_loaded"):
            raise ValueError("unknown segment lifecycle state")
        if life["load_k"] is None:
            self.cancelled += 1
            self.stop()
            return
        start, end = life["load_k"], life["end_k"]
        duration = life["duration_ticks"]
        if duration <= 0 or end < start or end > start + duration:
            raise ValueError("invalid segment execution interval")
        if life["state"] == "completed" and end != start + duration:
            raise ValueError("completed segment duration disagrees with lifecycle")
        if end == start:  # loaded into a stopped timer: no part of this segment executed
            self.cancelled += 1
            self.stop()
            return
        if self.previous and start != self.previous["end_tick"]:
            self.stop()
        if not any(unit):
            self.zero_steps += 1
            if self.previous:
                changes = ([k for k in self.limit_changes if start <= k <= end]
                           if self.limit_changes is not None else [])
                if changes or (self.limit_changes is None and self.previous["limit_signature"] != limit_signature(settings)):
                    self.uncertain_limits = True
                    if self.uncertain_since is None:
                        self.uncertain_since = changes[0] if changes else start
                self.previous["end_tick"] = end
            if life["state"] == "interrupted":
                self.stop()
            return
        profile = planner["motion_profile"]
        limits = bounds(settings, profile)
        initial = vector(unit, segment["v0"])
        # A zero-speed entry following a rounded zero-speed exit establishes rest, even
        # when the loader immediately starts the next block without a DDA-tick gap.
        if self.previous and segment["v0"] == 0 and all(abs(v) <= VELOCITY_TOLERANCE for v in self.previous["end"]):
            self.stop()
        # DDA's linear velocity interpolation for an interrupted segment, at its last executed tick.
        fraction = (end - start) / duration
        final_speed = number(segment["v0"]) + fraction * (number(segment["v1"]) - number(segment["v0"]))
        final = vector(unit, final_speed)
        planned_initial = vector(planner["unit"], segment["v0"])
        if self.previous:
            p = self.previous
            limits = bounds(settings, p["profile"])  # g2core uses the outgoing block's profile
            planned = [abs(b-a) for a, b in zip(p["planned_end"], planned_initial)]
            uncertainty = [a + abs(number(segment["v0"])) * e for a, e in zip(p["end_error"], unit_error)]
            measured = [abs(b-a) for a, b in zip(p["end"], initial)]
            changed_at_start = self.limit_changes is not None and start in self.limit_changes
            if changed_at_start or (self.limit_changes is None and p["limit_signature"] != limit_signature(settings)):
                self.uncertain_limits = True
                self.uncertain_since = self.uncertain_since if self.uncertain_since is not None else start
            if self.uncertain_limits:
                self.indeterminate_junction(measured, limits, start, "junction")
            else:
                self.compare(p["end"], initial, limits, start, "A", "junction", planned, uncertainty)
            self.compare(planned, measured, uncertainty, start, "D", "direction_estimate")
            if not self.uncertain_limits:
                self.within_uncertainty += sum(abs(v-b) <= e + VELOCITY_TOLERANCE for v, b, e in zip(measured, limits, uncertainty))
            if self.diagnostic:
                self.diagnostic(dict(program=self.program, tick=start, check="direction",
                    step=[abs(b-a) for a, b in zip(p["end"], initial)], planner_step=planned, uncertainty=uncertainty,
                    before_unit_error=p["unit_error"], after_unit_error=[u-v for u, v in zip(unit, planner["unit"])]))
        else:
            self.compare([0.0]*6, initial, limits, start, "C", "start", uncertainty=[abs(number(segment["v0"]))*e for e in unit_error])
        self.previous = dict(end=final, planned_end=vector(planner["unit"], final_speed), end_tick=end,
                             limit_signature=limit_signature(settings),
                             profile=profile, bounds=bounds(settings, profile), end_error=[abs(final_speed)*e for e in unit_error],
                             unit_error=[u-v for u, v in zip(unit, planner["unit"])])
        if self.limit_changes is not None:
            index = bisect.bisect_left(self.limit_changes, start)
            if index < len(self.limit_changes) and self.limit_changes[index] <= end:
                self.uncertain_limits = True
                if self.uncertain_since is None:
                    self.uncertain_since = self.limit_changes[index]
        if life["state"] == "interrupted":
            self.stop()


    def internal_jump(self, tick, before, after, unit, error, settings, planner, uncertain_since=None):
        uncertainty = [(abs(before)+abs(after))*e for e in error]
        since = uncertain_since if uncertain_since is not None else self.uncertain_since
        if since is not None and tick >= since:
            self.indeterminate_junction(vector(unit, after-before), bounds(settings, planner["motion_profile"]), tick, "internal")
            return
        self.compare(vector(unit, before), vector(unit, after), bounds(settings, planner["motion_profile"]),
                     tick, "A", "internal", uncertainty=uncertainty)


def scan(program, path, meta_path, diagnostic=None):
    from limits_blocks import Block, check_block_directions
    metadata = Metadata(meta_path)
    check = Check(program, diagnostic, metadata.limit_changes)
    ended, block = False, None
    for ordinal, record in enumerate(records(path)):
        if ordinal == 0 and record.get("t") != "header":
            raise ValueError(f"{program}: missing recording header")
        if record["t"] == "seg":
            item = (record, *metadata.segment(ordinal))
            life = item[2]
            usable = life["load_k"] is not None and life["end_k"] > life["load_k"]
            if block and (not usable or not block.accepts(item)):
                block.apply(check)
                block = None
            if not usable:
                check.segment(*item)
            elif block:
                block.add(item)
            else:
                block = Block(item)
        elif record["t"] == "end":
            ended = True
    if not ended:
        raise ValueError(f"{program}: truncated recording (missing end)")
    metadata.finish()
    if block:
        block.apply(check)
    check.stop()
    noise = check_block_directions(path, meta_path, check.block_directions)
    return dict(program=program, direction_noise=noise, segments=check.segments, zero_steps=check.zero_steps,
                cancelled=check.cancelled, indeterminate=check.indeterminate, within_uncertainty=check.within_uncertainty,
                violations=sorted(check.violations, key=lambda v: (v["tick"], v["check"], v["axis"])))
