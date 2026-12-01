#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
# Copyright (c) 2026 Riley Porter
"""Check that the host stand-ins carry the same board constants as the real gquintic-g files.

host/include/hardware.h and board_gpio.h copy values from board/gquintic/hardware.h and board_gpio.h (revision D,
no servo, no laser). This compares each copied #define with the real file, so the two can't drift silently.

    python3 scripts/check_hardware_constants.py      # exit 1 on any mismatch
"""
import re
import sys
from pathlib import Path

SIM = Path(__file__).resolve().parent.parent
G2 = SIM.parent / "g2core"

# name -> (host file, real file). MOTORS is checked separately (conditional in the real file).
PAIRS = {
    "hardware.h": ("board/gquintic/hardware.h",
                   ["TOOLS", "PWMS", "AXES", "MILLISECONDS_PER_TICK", "SYS_ID_DIGITS", "SYS_ID_LEN",
                    "FREQUENCY_DDA", "FREQUENCY_DWELL", "MIN_SEGMENT_MS"]),
    "board_gpio.h": ("board/gquintic/board_gpio.h", ["INPUT_LOCKOUT_MS", "D_IN_CHANNELS", "D_OUT_CHANNELS"]),
}


def defines(text: str) -> dict[str, list[str]]:
    """Every value each macro is #defined to (a header may define one under several #if branches)."""
    out: dict[str, list[str]] = {}
    for m in re.finditer(r"^\s*#define\s+(\w+)\s+(.+?)\s*(?://.*)?$", text, re.M):
        out.setdefault(m.group(1), []).append(m.group(2).strip())
    return out


def check(host_text: str, real_text: str, names: list[str]) -> list[str]:
    host, real = defines(host_text), defines(real_text)
    problems = []
    for n in names:
        if n not in host:
            problems.append(f"{n}: missing from the host file")
        elif n not in real:
            problems.append(f"{n}: not defined in the real file")
        elif host[n][-1] not in real[n]:
            problems.append(f"{n}: host {host[n][-1]!r}, real {real[n]}")
    return problems


def check_motors(host_text: str, real_text: str) -> list[str]:
    """Real: MOTORS is 5 for revision C, or with no servo and no laser; else 6. gquintic-g has neither."""
    host = defines(host_text).get("MOTORS", [None])[-1]
    rule = "QUINTIC_REVISION == 'C' or (!HAS_HOBBY_SERVO_MOTOR && !HAS_LASER)"
    if rule not in real_text or "#define MOTORS      5" not in real_text:
        return ["MOTORS: the real file's rule changed; re-derive the host value"]
    return [] if host == "5" else [f"MOTORS: host {host!r}, expected 5"]


def main() -> int:
    problems = []
    for host_name, (real_rel, names) in PAIRS.items():
        host_text = (SIM / "host" / "include" / host_name).read_text()
        real_text = (G2 / real_rel).read_text()
        problems += [f"{host_name}: {p}" for p in check(host_text, real_text, names)]
        if host_name == "hardware.h":
            problems += [f"hardware.h: {p}" for p in check_motors(host_text, real_text)]
    for p in problems:
        print(p)
    print("hardware constants:", "MISMATCH" if problems else "match")
    return 1 if problems else 0


if __name__ == "__main__":
    sys.exit(main())
