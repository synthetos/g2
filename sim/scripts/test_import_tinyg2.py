# SPDX-License-Identifier: GPL-2.0-only
# Copyright (c) 2026 Riley Porter
"""Unit tests for import_tinyg2.py (run: python3 -m unittest discover scripts)."""
import tempfile
import unittest
from pathlib import Path

import import_tinyg2 as imp

SAMPLE = r'''/* test_006_feedhold.h */
const char test_feedhold[] PROGMEM = "\
(MSG**** Feedhold Test [v1] ****)\n\
g55\n\
g0x0y0\n\
m30";

const char second[] = "g1 x1 f100\n\
g1 y\"1\"\n";
'''


class ImportTests(unittest.TestCase):
    def test_parses_each_array_into_lines(self):
        progs = imp.programs(SAMPLE)
        self.assertEqual([p[0] for p in progs], ["test_feedhold", "second"])
        self.assertEqual(progs[0][1], ["(MSG**** Feedhold Test [v1] ****)", "g55", "g0x0y0", "m30"])
        self.assertEqual(progs[1][1], ["g1 x1 f100", 'g1 y"1"'])

    def test_convert_writes_one_file_per_array_with_provenance(self):
        with tempfile.TemporaryDirectory() as d:
            src = Path(d) / "tests" / "test_006_feedhold.h"
            src.parent.mkdir()
            src.write_text(SAMPLE)
            out = Path(d) / "out"
            out.mkdir()
            written = imp.convert(src, out)
            self.assertEqual([p.name for p in written],
                             ["test_006_feedhold__test_feedhold.gcode", "test_006_feedhold__second.gcode"])
            first = (out / "test_006_feedhold__test_feedhold.gcode").read_text().splitlines()
            self.assertEqual(first[0], "(source: TinyG2 tests/test_006_feedhold.h, array test_feedhold)")
            self.assertEqual(first[1:], ["(MSG**** Feedhold Test [v1] ****)", "g55", "g0x0y0", "m30"])

    def test_progmem_before_the_name_and_single_array_files(self):
        text = 'const char PROGMEM gcode_file[] = "\\\nG20\\n\\\nM3\\n";'
        self.assertEqual(imp.programs(text), [("gcode_file", ["G20", "M3"])])
        with tempfile.TemporaryDirectory() as d:
            src = Path(d) / "gcode" / "gcode_circles2.h"
            src.parent.mkdir()
            src.write_text(text)
            self.assertEqual([p.name for p in imp.convert(src, Path(d))], ["gcode_circles2.gcode"])

    def test_adjacent_literals_join(self):
        self.assertEqual(imp.programs('const char a[] = "g0" "x1\\n";')[0][1], ["g0x1"])


if __name__ == "__main__":
    unittest.main()
