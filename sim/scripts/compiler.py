#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
# Copyright (c) 2026 Riley Porter
"""Compiler selection and a content-stable build signature (also used by make)."""
import json
import os
from pathlib import Path
import shlex
import shutil
import subprocess
import sys


def command(variable="CXX"):
    value = os.environ.get(variable, "g++" if variable == "CXX" else "cc")
    argv = shlex.split(value)
    if not argv:
        raise ValueError(f"{variable} must name a compiler")
    return argv


def fingerprint(variable):
    argv = command(variable)
    return dict(command=argv, executable=shutil.which(argv[0]),
                version=subprocess.check_output(argv + ["--version"], text=True),
                target=subprocess.check_output(argv + ["-dumpmachine"], text=True))


def update_stamp(path):
    content = json.dumps(dict(compilers={v: fingerprint(v) for v in ("CC", "CXX")},
                             flags={v: os.environ.get(v, "") for v in
                                    ("CPPFLAGS", "CXXFLAGS", "LDFLAGS")}), sort_keys=True) + "\n"
    if not path.exists() or path.read_text() != content:
        path.write_text(content)


if __name__ == "__main__":
    try:
        update_stamp(Path(sys.argv[1]))
    except (OSError, ValueError, subprocess.SubprocessError) as error:
        sys.exit(f"compiler: {error}")
