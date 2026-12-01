#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
# Copyright (c) 2026 Riley Porter
"""Recording-based motion-limit checks for g2core (standard library only).

Example (from sim/):
  python3 scripts/limits.py --corpus corpus --work-dir results/baseline \
    --sim './build/g2core-sim {program} --setup corpus/_setup.gcode --out {out} --meta {meta}' \
    --known limits-known.json --survey

Or check existing main recordings plus their .meta.jsonl sidecars:
  python3 scripts/limits.py --recordings results/baseline/recordings --known limits-known.json

Every new, removed or materially changed known violation fails. --survey prints every
program and the worst violation, then still returns the gate's status. --report writes
all measured violations for review; it never overwrites the known-failures file itself.
"""
import argparse
import json
import math
from pathlib import Path
import sys
import subprocess

from limits_core import scan
from limits_time import invoke, symmetry


def key(entry):
    return (entry["program"], entry["check"], entry.get("tick"), entry.get("axis"), entry.get("phase"))


def compare_known(observed, known):
    actual = {key(v): v for v in observed}
    expected = {key(v): v for v in known}
    if len(actual) != len(observed) or len(expected) != len(known):
        raise ValueError("duplicate violation identity")
    differences = []
    for identity in sorted(actual.keys() - expected.keys()):
        differences.append(("ADDED", actual[identity]))
    for identity in sorted(expected.keys() - actual.keys()):
        differences.append(("REMOVED", expected[identity]))
    for identity in sorted(actual.keys() & expected.keys()):
        # Evidence must not silently drift while the identity remains present. This comparison is
        # only serialization-level tolerance, independent of the physical threshold in limits_core.
        def same(a, b):
            if isinstance(a, dict) and isinstance(b, dict):
                return a.keys() == b.keys() and all(same(a[k], b[k]) for k in a)
            if isinstance(a, list) and isinstance(b, list):
                return len(a) == len(b) and all(same(x, y) for x, y in zip(a, b))
            if isinstance(a, (int, float)) and not isinstance(a, bool) and isinstance(b, (int, float)) and not isinstance(b, bool):
                return math.isclose(a, b, rel_tol=1e-6, abs_tol=1e-6)
            return type(a) is type(b) and a == b
        # These are human explanations in the known table, not recorded evidence.
        annotations = {"finding", "kind", "cause", "cross_check", "junction_corrected", "related"}
        expected_evidence = {k: v for k, v in expected[identity].items() if k not in annotations}
        if not same(actual[identity], expected_evidence):
            differences.append(("CHANGED", dict(actual=actual[identity], expected=expected[identity])))
    return differences


def corpus_runs(args):
    root, work = Path(args.corpus), Path(args.work_dir) / "recordings"
    programs = sorted(p for p in root.rglob("*.gcode") if not p.name.startswith("_"))
    for source in programs:
        name = source.relative_to(root).with_suffix("")
        output = work / name.with_suffix(".jsonl")
        invoke(args.sim, source, output, work / name.with_suffix(".meta.jsonl"))
    return work


def recording_paths(root):
    return sorted(p for p in root.rglob("*.jsonl*")
                  if p.name not in {"config_table.jsonl", "status_messages.jsonl", "print_formats.jsonl"}
                  and not any(tag in p.name for tag in (".meta.", ".planner.", ".parser.", ".cm.", ".cycles.")))


def survey_line(result):
    violations = result["violations"]
    worst = max(violations, key=lambda v: v["step"] / max(v["bound"], 1e-300), default=None)
    print(f'{result["program"]}: violations={len(violations)} segments={result["segments"]} '
          f'zero_steps={result["zero_steps"]} cancelled={result["cancelled"]} indeterminate={result["indeterminate"]} within_uncertainty={result["within_uncertainty"]} worst={json.dumps(worst, sort_keys=True)} direction_noise={json.dumps(result["direction_noise"], sort_keys=True)}')


def execute(args):
    if (args.corpus or args.sim) and not args.work_dir:
        raise ValueError("--work-dir is required for simulator output")
    if args.corpus and not args.sim:
        raise ValueError("--corpus requires --sim")
    root = corpus_runs(args) if args.corpus else Path(args.recordings) if args.recordings else None
    results, violations, times = [], [], []
    diagnostic_file = None
    try:
        if args.diagnostics:
            diagnostic_file = open(args.diagnostics, "w")
        diagnostic = (lambda entry: diagnostic_file.write(json.dumps(entry) + "\n")) if diagnostic_file else None
        if root:
            paths = recording_paths(root)
            if not paths:
                raise ValueError(f"{root}: no recordings")
            for path in paths:
                relative = path.relative_to(root)
                name = str(relative).removesuffix(".gz").removesuffix(".jsonl")
                meta_root = Path(args.meta_dir) if args.meta_dir else root
                meta = meta_root / (name + ".meta.jsonl")
                result = scan(name, path, meta, diagnostic)
                results.append(result)
                violations.extend(result["violations"])
                if args.survey:
                    survey_line(result)
        if args.sim:
            times, time_violations = symmetry(args.sim, Path(args.work_dir) / "symmetry")
            violations.extend(time_violations)
            for time in times:
                print(json.dumps(time, sort_keys=True))
    finally:
        if diagnostic_file:
            diagnostic_file.close()
    if not root and not args.sim:
        raise ValueError("supply --recordings, --corpus, or --sim")
    report = dict(version=1, programs=results, symmetry=times, violations=violations)
    if args.report:
        Path(args.report).write_text(json.dumps(report, indent=2, sort_keys=True) + "\n")
    known_file = json.loads(Path(args.known).read_text()) if args.known else None
    known = known_file["violations"] if known_file else []
    manifest_differences = []
    if root and known_file:
        expected_programs = set(known_file["programs"])
        actual_programs = {r["program"] for r in results}
        for name in sorted(expected_programs - actual_programs):
            manifest_differences.append(("MISSING PROGRAM", name))
        for name in sorted(actual_programs - expected_programs):
            manifest_differences.append(("NEW PROGRAM", name))
    # A recordings-only or symmetry-only invocation checks the corresponding subset of the table.
    known = [v for v in known if (v["check"] == "B" and args.sim) or (v["check"] != "B" and root)]
    differences = manifest_differences + compare_known(violations, known)
    for kind, entry in differences:
        print(f"{kind} {json.dumps(entry, sort_keys=True)}")
    print(f"{len(results)} programs, {len(violations)} violations, {len(differences)} unexpected/stale/changed")
    return bool(differences)


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    for option in ("recordings", "meta-dir", "corpus", "sim", "work-dir", "known", "report", "diagnostics"):
        parser.add_argument("--" + option)
    parser.add_argument("--survey", action="store_true")
    try:
        return execute(parser.parse_args())
    except (OSError, ValueError, KeyError, StopIteration, subprocess.SubprocessError) as exc:
        print(f"limits: {exc}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    sys.exit(main())
