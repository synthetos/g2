# SPDX-License-Identifier: GPL-2.0-only
# Copyright (c) 2026 Riley Porter
"""Invalid simulator directives must fail before motion begins."""
from pathlib import Path
import subprocess
import tempfile
import unittest
import toolpath  # noqa: F401  (must precede the tools imports)
import recordings


@unittest.skipUnless(recordings.BINARY.exists(), "build the simulator first")
class InputValidation(unittest.TestCase):
    def test_invalid_lines_report_file_and_line(self):
        cases = [";@swtich 1 X <= -20", ";@end nope", ";@end 1x", ";@resume typo",
                 ";@end", ";@800x !", ";@-1 !", ";@4294967296 !", ";@800 ",
                 ";@switch nonsense", ";@switch 1 X <= nan", ";@switch 1 X <= 20 typo", "G" * 512, "G" * 1024,
                 ";@1600 ~\n;@800 !"]
        with tempfile.TemporaryDirectory() as tmp:
            source = Path(tmp) / "invalid.gcode"
            for text in cases:
                with self.subTest(text=text[:40]):
                    source.write_text("; comment\n" + text + "\n")
                    result = subprocess.run([str(recordings.BINARY), str(source)], capture_output=True, text=True)
                    self.assertNotEqual(result.returncode, 0)
                    line = 3 if "\n" in text else 2
                    self.assertIn(f"{source}:{line}:", result.stderr)

    def test_equal_times_and_final_unterminated_line(self):
        with tempfile.TemporaryDirectory() as tmp:
            source = Path(tmp) / "valid.gcode"
            source.write_text(";@1 ?\n;@1 ?\n;@end 2")
            result = subprocess.run([str(recordings.BINARY), str(source)], capture_output=True, text=True)
            self.assertEqual(result.returncode, 0, result.stderr)
