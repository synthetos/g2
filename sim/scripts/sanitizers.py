#!/usr/bin/env python3
"""Summarize distinct sanitizer reports and compare the reviewed set (a nonblocking CI job)."""
import argparse
import json
from pathlib import Path
import re
import sys

LOCATION = re.compile(r"(?P<file>(?:g2core|host)/[^\s:]+):(?P<line>\d+)(?::\d+)?")


def ub_kind(message):
    for fragment, kind in [
        ("signed integer overflow", "signed-integer-overflow"),
        ("cannot be represented in type", "unrepresentable-value"),
        ("out of bounds", "index-out-of-bounds"),
        ("null pointer", "null-pointer"),
        ("misaligned address", "misaligned-address"),
        ("not a valid value", "invalid-value"),
        ("insufficient space", "insufficient-object-space"),
        ("shift exponent", "invalid-shift-exponent"),
    ]:
        if fragment in message:
            return kind
    # Keep unknown diagnostics visible verbatim until their kind has been reviewed.
    return "unclassified: " + message


def parse(path, program):
    reports = set()
    pending = None
    for line in path.read_text(errors="replace").splitlines():
        if "ERROR: AddressSanitizer:" in line:
            pending = line.split("ERROR: AddressSanitizer:", 1)[1].strip().split()[0].rstrip(":")
        if "SUMMARY: AddressSanitizer:" in line:
            kind = line.split("SUMMARY: AddressSanitizer:", 1)[1].strip().split()[0].rstrip(":")
            location = LOCATION.search(line)
            reports.add(("address", kind, location["file"] if location else "unknown",
                         int(location["line"]) if location else 0))
            pending = None
        elif "runtime error:" in line:
            location = LOCATION.search(line)
            message = line.split("runtime error:", 1)[1].strip()
            reports.add(("undefined", ub_kind(message), location["file"] if location else "unknown",
                         int(location["line"]) if location else 0))
        elif "undefined base method reached:" in line:
            reports.add(("simulator", line.split("reached:", 1)[1].strip(), "host/src/sanitizer_bases.cpp", 0))
        elif "AddressSanitizer:DEADLYSIGNAL" in line:
            pending = pending or "DEADLYSIGNAL"
    if pending:
        reports.add(("address", pending, "unknown", 0))
    return [dict(program=program, sanitizer=s, kind=k, file=f, line=n) for s, k, f, n in sorted(reports)]


def inventory(root):
    summary = json.loads((root / "summary.json").read_text())
    programs = sorted(p["program"] for p in summary["programs"])
    reports = []
    for result in summary["programs"]:
        name = result["program"]
        stderr = root / (name + ".stderr.txt")
        found = parse(stderr, name)
        if result["status"] and not found:
            found.append(dict(program=name, sanitizer="process", kind="exit-without-diagnostic",
                              file="unknown", line=0))
        reports.extend(found)
    return dict(version=1, programs=programs, reports=sorted(reports, key=lambda r: json.dumps(r, sort_keys=True)))


def differences(expected, actual):
    failures = 0
    if expected["programs"] != actual["programs"]:
        print("CHANGED sanitizer program manifest")
        failures += 1
    old = {json.dumps(r, sort_keys=True) for r in expected["reports"]}
    new = {json.dumps(r, sort_keys=True) for r in actual["reports"]}
    for label, entries in [("ADDED", new - old), ("REMOVED", old - new)]:
        for entry in sorted(entries):
            print(label, entry)
            failures += 1
    return failures


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--recordings", type=Path, required=True)
    parser.add_argument("--known", type=Path, required=True)
    parser.add_argument("--report", type=Path, required=True)
    args = parser.parse_args()
    actual = inventory(args.recordings)
    args.report.write_text(json.dumps(actual, indent=2, sort_keys=True) + "\n")
    expected = json.loads(args.known.read_text())
    if expected.get("version") != 1:
        raise ValueError("unsupported known sanitizer report version")
    failed = differences(expected, actual)
    print(f"SANITIZERS {len(actual['programs'])} programs, {len(actual['reports'])} distinct reports, {failed} changes")
    return int(bool(failed))


if __name__ == "__main__":
    try:
        sys.exit(main())
    except (OSError, ValueError, KeyError) as error:
        sys.exit(f"sanitizers: {error}")
