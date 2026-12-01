# SPDX-License-Identifier: GPL-2.0-only
# Copyright (c) 2026 Riley Porter
"""Symbol export must work when the executable path contains shell punctuation."""
from pathlib import Path
import shutil
import subprocess
import tempfile
import unittest
import toolpath  # noqa: F401  (must precede the tools imports)
import recordings


@unittest.skipUnless(recordings.BINARY.exists(), "build the simulator first")
class SymbolPaths(unittest.TestCase):
    def test_quote_in_executable_path(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            binary = root / "sim's executable"
            shutil.copy2(recordings.BINARY, binary)
            program = root / "p.gcode"
            program.write_text("G21\nM2\n")
            for name, executable in (("normal", recordings.BINARY), ("quoted", binary)):
                subprocess.run([str(executable), str(program), "--dump-config", str(root / name),
                                "--out", str(root / (name + '.jsonl'))], check=True, capture_output=True)
            self.assertEqual((root / "normal").read_bytes(), (root / "quoted").read_bytes())
            self.assertIn(b'cm_get', (root / "quoted").read_bytes())
