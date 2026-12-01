# SPDX-License-Identifier: GPL-2.0-only
# Copyright (c) 2026 Riley Porter
import os
from pathlib import Path
import subprocess
import tempfile
import unittest
from unittest.mock import patch
import compiler


class CompilerSelection(unittest.TestCase):
    def test_selection_and_empty_rejection(self):
        with patch.dict(os.environ, {"CXX": "ccache g++-14", "CC": "gcc-14"}):
            self.assertEqual(compiler.command(), ["ccache", "g++-14"])
            self.assertEqual(compiler.command("CC"), ["gcc-14"])
        with patch.dict(os.environ, {"CXX": ""}):
            with self.assertRaises(ValueError):
                compiler.command()

    def test_stamp_changes_only_when_build_identity_changes(self):
        with tempfile.TemporaryDirectory() as tmp, patch.object(compiler, "fingerprint", return_value="first"):
            stamp = Path(tmp) / "compiler.json"
            compiler.update_stamp(stamp)
            os.utime(stamp, ns=(1, 1))
            compiler.update_stamp(stamp)
            self.assertEqual(stamp.stat().st_mtime_ns, 1)
            with patch.object(compiler, "fingerprint", return_value="second"):
                compiler.update_stamp(stamp)
            self.assertNotEqual(stamp.stat().st_mtime_ns, 1)

    def test_make_honors_environment_and_rebuilds_on_compiler_change(self):
        root = Path(__file__).resolve().parents[1]
        with tempfile.TemporaryDirectory() as tmp:
            build = Path(tmp) / "build"
            log = Path(tmp) / "calls"
            for name in ("one", "two"):
                driver = Path(tmp) / name
                driver.write_text('#!/bin/sh\nif [ "$1" = --version ] || [ "$1" = -dumpmachine ]; then echo '+name+'; exit; fi\necho '+name+' >> "'+str(log)+'"\nwhile [ "$1" != -o ]; do shift; done\nshift\ntouch "$1"\n')
                driver.chmod(0o755)
                env = dict(os.environ, CXX=str(driver), CC=str(driver))
                invocation = ["make", "-s", "-C", str(root), f"BUILD={build}", str(build / "host_globals.o")]
                subprocess.run(invocation, env=env, check=True, capture_output=True)
                subprocess.run(invocation, env=env, check=True, capture_output=True)
            self.assertEqual(log.read_text().splitlines(), ["one", "two"])
