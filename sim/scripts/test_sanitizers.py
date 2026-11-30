import json
from pathlib import Path
import tempfile
import unittest

import sanitizers


class SanitizerReports(unittest.TestCase):
    def test_deduplicates_kind_file_line_without_addresses(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / 'stderr'
            path.write_text('SUMMARY: AddressSanitizer: stack-buffer-overflow ../g2core/planner.cpp:374 in f()\n' * 2
                            + '../g2core/stepper.cpp:88:9: runtime error: signed integer overflow: 1 + 2\n'
                            + '../g2core/stepper.cpp:88:9: runtime error: signed integer overflow: 3 + 4\n')
            reports = sanitizers.parse(path, 'one')
            self.assertEqual(len(reports), 2)
            self.assertEqual({r['line'] for r in reports}, {374, 88})

    def test_truncated_or_unknown_diagnostics_remain_visible(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / 'stderr'
            path.write_text('==42==ERROR: AddressSanitizer: SEGV on unknown address\n'
                            '../g2core/config.cpp:1: runtime error: something new\n')
            reports = sanitizers.parse(path, 'one')
            self.assertEqual(len(reports), 2)
            self.assertTrue(any(r['kind'].startswith('unclassified:') for r in reports))
            self.assertTrue(any(r['kind'] == 'SEGV' for r in reports))

    def test_new_stale_and_missing_programs_fail(self):
        clean = dict(programs=['one'], reports=[])
        report = dict(programs=['one'], reports=[dict(program='one', kind='bad')])
        self.assertEqual(sanitizers.differences(clean, clean), 0)
        self.assertEqual(sanitizers.differences(clean, report), 1)
        self.assertEqual(sanitizers.differences(report, clean), 1)
        self.assertEqual(sanitizers.differences(clean, dict(programs=[], reports=[])), 1)

    def test_process_failure_without_report_cannot_be_clean(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            (root / 'summary.json').write_text(json.dumps(dict(programs=[dict(program='one', status=1)])))
            (root / 'one.stderr.txt').write_text('')
            report = sanitizers.inventory(root)
            self.assertEqual(report['reports'][0]['kind'], 'exit-without-diagnostic')
