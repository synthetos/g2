# SPDX-License-Identifier: GPL-2.0-only
# Copyright (c) 2026 Riley Porter
"""Audit motion objects against the target libm, before linker wrapping hides imports.

Set G2CORE_SIM to another build's executable to audit that build (including -O0).
Host adapter objects are deliberately outside the motion-source boundary.
"""
import subprocess
import unittest
from pathlib import Path

import toolpath  # noqa: F401  (must precede the tools imports)
import recordings
from compiler import command

# Correctly rounded sqrt or exact integral rounding: host implementations are suitable.
EXACT_HOST = {"sqrtf", "round", "roundf", "floor"}
# Non-exact exception: jogging alone uses host double pow. Its result can depend
# on host libm; no passthrough wrapper makes this a fixed algorithm.
PENDING = {("cycle_jogging.o", "pow")}


def output(*args):
    return subprocess.check_output(args, text=True).split()


def unapproved(imports, wrappers):
    return {(obj, symbol) for obj, symbol in imports
            if symbol not in wrappers and symbol not in EXACT_HOST
            and (obj, symbol) not in PENDING}


class MathImports(unittest.TestCase):
    def test_new_transcendental_and_moved_exception_fail(self):
        imports = {("plan_arc.o", "sinf"), ("plan_arc.o", "sin"),
                   ("cycle_jogging.o", "pow"), ("plan_line.o", "pow"),
                   ("plan_line.o", "sqrtf")}
        self.assertEqual(unapproved(imports, {"sinf"}),
                         {("plan_arc.o", "sin"), ("plan_line.o", "pow")})

    def test_motion_math_imports_are_wrapped_or_explicitly_allowed(self):
        binary = recordings.BINARY.resolve()
        build = binary.parent
        make = ["make", "--no-print-directory", "-s", "-C", str(recordings.ROOT),
                f"BUILD={build}"]
        objects = output(*make, "print-motion-objects")
        wrappers = set(output(*make, "print-wrappers"))
        libm = output(*command(), "-m32", "-print-file-name=libm.so.6")[0]
        self.assertTrue(Path(libm).is_file(), "32-bit libm must be available for the audit")
        exports = {word.split("@")[0] for word in output("nm", "-D", "--defined-only", libm)}
        imports = set()
        for obj in objects:
            symbols = set(output("nm", "-u", obj)) & exports
            imports.update((Path(obj).name, symbol) for symbol in symbols)
        self.assertTrue(imports, "audit must inspect actual math imports")
        self.assertEqual(unapproved(imports, wrappers), set(),
                         "new math dependency: use a fixed kernel or review an explicit exception")
        defined = set(output("nm", "--defined-only", str(binary)))
        missing = {symbol for _, symbol in imports if symbol in wrappers
                   and "__wrap_" + symbol not in defined}
        self.assertEqual(missing, set(), "declared math wrappers must exist in the executable")
