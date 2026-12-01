# SPDX-License-Identifier: GPL-2.0-only
# Copyright (c) 2026 Riley Porter
"""Generate and reverse identical geometric paths; run either simulator without a shell."""
import math
import json
from pathlib import Path
import shlex
import subprocess

from limits_core import records, number

TIME_ABSOLUTE = 1 / 400_000  # one DDA tick, seconds
TIME_RELATIVE = 1e-5  # 10 ppm for accumulated f32 segment durations
CASES = [
    ("long_line", [(0, 0), (100, 0)], 1000),
    ("short_line", [(0, 0), (0.01, 0)], 1000),
    ("short_collinear_stop", [(0, 0), (1, 0), (2, 0), (3, 0), (6, 0)], 333),
    # 40 mm/min is below the default 97.43 bound even for a full reversal, isolating #532.
    ("square_below_junction_bound", [(0, 0), (1, 0), (1, 1), (0, 1), (0, 0)], 40),
]


def program(points, feed, preamble=""):
    text = f"G21 G90 G94\nG92 X{points[0][0]} Y{points[0][1]}\nF{feed}\n"
    text += preamble
    text += "".join(f"G1 X{x} Y{y}\n" for x, y in points[1:])
    return text + "M2\n"


def invoke(command, source, output, meta):
    """Split first, then substitute each argument: paths with spaces stay one argument."""
    args = [arg.format(program=str(source), out=str(output), meta=str(meta)) for arg in shlex.split(command)]
    if not any("{program}" in a for a in shlex.split(command)) or not any("{out}" in a for a in shlex.split(command)):
        raise ValueError("--sim must contain {program} and {out} placeholders")
    output.parent.mkdir(parents=True, exist_ok=True)
    subprocess.run(args, check=True, timeout=300, stdout=subprocess.DEVNULL)


def duration(path):
    total, count, ended = 0.0, 0, False
    for record in records(path):
        if record["t"] == "seg":
            dt = number(record["dt"])
            if dt <= 0:
                raise ValueError("segment duration must be positive")
            total += dt * 60
            count += 1
        elif record["t"] == "tx":
            try:
                reply = json.loads(record["s"])
            except ValueError:
                continue
            # Startup is an unsolicited status-15 announcement, not a rejected command.
            initializing = (isinstance(reply, dict) and reply.get("f", [1, 0])[1] == 15
                            and reply.get("r", {}).get("msg") == "Loading configs from EEPROM"
                            and "fv" in reply.get("r", {}) and count == 0)
            if isinstance(reply, dict) and reply.get("f", [1, 0])[1] != 0 and not initializing:
                raise ValueError(f"{path}: generated program was rejected: {record['s']}")
        elif record["t"] == "end":
            ended = True
    if not ended or count == 0 or not math.isfinite(total):
        raise ValueError(f"{path}: missing motion or end record")
    return total


def symmetry(command, directory):
    directory = Path(directory)
    directory.mkdir(parents=True, exist_ok=True)
    results, violations = [], []
    cases = [(name, points, feed, "") for name, points, feed in CASES]
    # Static factors make mirrored paths comparable; timed factor changes are corpus cases.
    for factor in (0.5, 2.0):
        for name, points, feed in CASES[2:]:
            cases.append((f"{name}_fro_{factor:g}", points, feed, f"{{fro:{factor:g}}}\n"))
    for name, points, feed, preamble in cases:
        times = []
        for label, vertices in [("forward", points), ("reverse", list(reversed(points)))]:
            source = directory / f"{name}-{label}.gcode"
            output = source.with_suffix(".jsonl")
            source.write_text(program(vertices, feed, preamble))
            invoke(command, source, output, source.with_suffix(".meta.jsonl"))
            times.append(duration(output))
        forward, reverse = times
        delta = abs(forward - reverse)
        tolerance = TIME_ABSOLUTE + TIME_RELATIVE * max(times)
        result = dict(program=name, check="B", forward=forward, reverse=reverse, delta=delta, tolerance=tolerance)
        results.append(result)
        if delta > tolerance:
            violations.append(result)
    return results, violations
