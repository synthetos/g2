#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
# Copyright (c) 2026 Riley Porter
"""Convert TinyG2's canned test programs (C string literals in tests/*.h and gcode/*.h) to corpus .gcode files.

TinyG2 stores each program as `const char name[] PROGMEM = "line\\n\\` ... `";` (or `const char PROGMEM name[]`).
Each file becomes <out_dir>/<file stem>.gcode; a file holding several arrays becomes <stem>__<array>.gcode
each. The first line is a comment naming the source file and array.

    python3 scripts/import_tinyg2.py <TinyG2 dir> <out_dir> [header.h ...]
"""
import re
import sys
from pathlib import Path

ARRAY = re.compile(r'const\s+char\s+(?:PROGMEM\s+)?(\w+)\s*\[\s*\]\s*(?:PROGMEM\s*)?=\s*"(.*?)"\s*;', re.S)


def programs(text: str) -> list[tuple[str, list[str]]]:
    """(array name, G-code lines) for each string array in a C header."""
    out = []
    for name, body in ARRAY.findall(text):
        body = body.replace("\\\n", "")           # line continuations
        body = re.sub(r'"\s*"', "", body)            # adjacent literals "a" "b"
        lines = [unescape(l).strip() for l in body.split("\\n")]
        out.append((name, [l for l in lines if l]))
    return out


def unescape(s: str) -> str:
    """The C escapes these programs use."""
    return s.replace('\\"', '"').replace("\\t", "\t").replace("\\\\", "\\")


def convert(src: Path, out_dir: Path) -> list[Path]:
    written = []
    progs = programs(src.read_text(errors="replace"))
    for name, lines in progs:
        stem = src.stem if len(progs) == 1 else f"{src.stem}__{name}"
        dst = out_dir / f"{stem}.gcode"
        header = f"(source: TinyG2 {src.parent.name}/{src.name}, array {name})"
        dst.write_text("\n".join([header, *lines]) + "\n")
        written.append(dst)
    return written


def main(argv: list[str]) -> int:
    if len(argv) < 3:
        print(__doc__)
        return 2
    root, out_dir = Path(argv[1]), Path(argv[2])
    out_dir.mkdir(parents=True, exist_ok=True)
    for rel in argv[3:]:
        for dst in convert(root / rel, out_dir):
            print(dst)
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv))
