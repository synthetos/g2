#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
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


def entries_delta(expected, actual):
    old = {json.dumps(r, sort_keys=True) for r in expected}
    new = {json.dumps(r, sort_keys=True) for r in actual}
    return ([dict(change="ADDED", report=json.loads(r)) for r in sorted(new - old)]
            + [dict(change="REMOVED", report=json.loads(r)) for r in sorted(old - new)])


def sites(reports):
    # A source finding's manifestation in any one program is unstable after undefined behavior.
    return [dict(zip(("sanitizer", "kind", "file", "line"), site)) for site in sorted({
        (r["sanitizer"], r["kind"], r["file"], r["line"]) for r in reports})]


def compare(expected, actual, reference_compiler=True):
    site_deltas = entries_delta(sites(expected["sites"]), sites(actual["reports"]))
    program_deltas = entries_delta(expected["baseline_reports"], actual["reports"])
    manifest_changed = expected["programs"] != actual["programs"]
    if manifest_changed:
        print("CHANGED sanitizer program manifest")
    other = {json.dumps(sites([entry])[0], sort_keys=True): entry
             for entry in expected.get("sites_reported_by_other_compilers", [])}
    for delta in site_deltas:
        prior = other.get(json.dumps(delta["report"], sort_keys=True))
        if not reference_compiler and delta["change"] == "ADDED" and prior:
            delta.update(change="KNOWN_OTHER_COMPILER", reported_by=prior["reported_by"],
                         finding=prior.get("finding"))
            print("KNOWN FROM", prior["reported_by"], "SITE", json.dumps(delta["report"], sort_keys=True))
        else:
            print(delta["change"], "SITE", json.dumps(delta["report"], sort_keys=True))
    for delta in program_deltas:
        print("OBSERVATION", delta["change"], json.dumps(delta["report"], sort_keys=True))
    actual.update(version=2, site_deltas=site_deltas, program_deltas=program_deltas,
                  manifest_changed=manifest_changed)
    return sum(delta["change"] != "KNOWN_OTHER_COMPILER" for delta in site_deltas) + int(manifest_changed)


def compiler_major(version):
    """Missing identification is informational; a failed or malformed query is an error."""
    if version is None:
        return None
    if not re.fullmatch(r"[0-9]+(?:\.[0-9]+)*", version):
        raise ValueError(f"unreadable compiler version {version!r}; expected numeric dotted version")
    return version.split(".")[0]


def same_compiler(reference, version):
    """Judge the reviewed GCC major, including later point releases."""
    return compiler_major(version) == str(reference["major"])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--recordings", type=Path, required=True)
    parser.add_argument("--known", type=Path, required=True)
    parser.add_argument("--report", type=Path, required=True)
    parser.add_argument("--compiler-version", help="version of the compiler that built the binary, as printed by "
                        "-dumpfullversion; a different major or unidentified version reports differences without failing")
    args = parser.parse_args()
    try:
        compiler_major(args.compiler_version)
    except ValueError as error:
        parser.error(str(error))
    actual = inventory(args.recordings)
    expected = json.loads(args.known.read_text())
    if expected.get("version") != 2:
        raise ValueError("unsupported known sanitizer report version")
    reference = expected["compiler"]
    judged = same_compiler(reference, args.compiler_version)
    failed = compare(expected, actual, reference_compiler=judged)
    actual.update(compiler_version=args.compiler_version, reference_compiler=reference)
    args.report.write_text(json.dumps(actual, indent=2, sort_keys=True) + "\n")
    print(f"SANITIZERS {len(actual['programs'])} programs, {len(actual['reports'])} distinct reports, {failed} site/manifest changes")
    if not judged:
        # Which reports a sanitizer runtime can make depends on the compiler; only the reference compiler is judged.
        print(f"NOT JUDGED: reference was made with {reference['name']} {reference['version']}; "
              f"this binary's compiler version is {args.compiler_version or 'unknown'}; "
              "differences above are for information")
        return 0
    return int(bool(failed))


if __name__ == "__main__":
    try:
        sys.exit(main())
    except (OSError, ValueError, KeyError) as error:
        sys.exit(f"sanitizers: {error}")
