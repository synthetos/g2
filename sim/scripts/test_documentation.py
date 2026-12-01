# SPDX-License-Identifier: GPL-2.0-only
# Copyright (c) 2026 Riley Porter
"""Derive corpus and optional trace counts instead of silently retaining stale prose."""
from pathlib import Path
import re
import unittest
import gen_traces

ROOT = Path(__file__).resolve().parents[1]


class Documentation(unittest.TestCase):
    def test_corpus_counts(self):
        document = (ROOT / "docs/simulator.md").read_text()
        for group in ("feature", "tinyg2"):
            count = len(list((ROOT / "corpus" / group).glob("*.gcode")))
            self.assertIn(f"`corpus/{group}/` ({count})", document)

    @unittest.skipUnless((gen_traces.BUILD / "gcode_parser.o").exists(), "optional trace objects not built")
    def test_trace_counts(self):
        _, roles = gen_traces.sets()
        document = (ROOT / "docs/simulator.md").read_text()
        parser = document.split("## Parser trace", 1)[1].split("## Canonical-machine trace", 1)[0]
        cm = document.split("## Canonical-machine trace", 1)[1].split("## Planner trace", 1)[0]
        planner = document.split("## Planner trace", 1)[1].split("## ", 1)[0]
        self.assertIn(f"Each of the {len(roles['parser'])} functions", parser)
        for section, prefix in ((cm, "cm"), (planner, "pl")):
            self.assertIn(f"({len(roles[prefix + '_entry'])} entry points:", section)
            self.assertIn(f"({len(roles[prefix + '_import'])} functions", section)

    def test_output_types_documented(self):
        document = (ROOT / "docs/simulator.md").read_text().split("## Motion limits", 1)[0]
        for kind in ("header", "seg", "dwell", "oobdwell", "cmd", "out", "in", "pm", "en", "me", "md", "tx", "end"):
            self.assertIn(f"`{kind}`", document)
