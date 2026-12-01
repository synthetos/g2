# SPDX-License-Identifier: GPL-2.0-only
import contextlib
import io
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

import sanitizers


class SanitizerReports(unittest.TestCase):
    def test_only_reviewed_compiler_major_is_judged(self):
        reference = dict(name='g++-14', major=14, version='14.2.0')
        for version in ('14.1.0', '14.2.0', '14.2.1', '14.3.0'):
            self.assertTrue(sanitizers.same_compiler(reference, version))
        for version in (None, '13.3.0', '16.2.1'):
            self.assertFalse(sanitizers.same_compiler(reference, version))

    def test_cli_keeps_differences_but_only_fails_reviewed_compiler(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            (root / 'summary.json').write_text(json.dumps(dict(programs=[dict(program='one', status=0)])))
            (root / 'one.stderr.txt').write_text(
                'SUMMARY: AddressSanitizer: stack-buffer-overflow ../g2core/planner.cpp:374 in f()\n')
            known = root / 'known.json'
            known.write_text(json.dumps(dict(version=2, compiler=dict(name='g++-14', major=14, version='14.2.0'),
                                             programs=['one'], sites=[], baseline_reports=[])))
            report = root / 'report.json'
            args = ['sanitizers', '--recordings', str(root), '--known', str(known), '--report', str(report)]
            for version, status in [('14.2.0', 1), ('14.2.1', 1), ('16.2.1', 0), (None, 0)]:
                output = io.StringIO()
                argv = args + (['--compiler-version', version] if version else [])
                with patch('sys.argv', argv), contextlib.redirect_stdout(output):
                    self.assertEqual(sanitizers.main(), status)
                result = json.loads(report.read_text())
                self.assertEqual(len(result['site_deltas']), 1)
                self.assertEqual(len(result['reports']), 1)
                self.assertEqual('NOT JUDGED' in output.getvalue(), status == 0)

    def test_cli_rejects_malformed_compiler_before_reading_inventory(self):
        for version in ('', ' ', 'unknown', '14.bad', '14.', '14..2', '14.2.0 extra', '１４.２'):
            args = ['sanitizers', '--recordings', 'unused', '--known', 'unused',
                    '--report', 'unused', '--compiler-version', version]
            error = io.StringIO()
            with patch('sys.argv', args), contextlib.redirect_stderr(error):
                with self.assertRaises(SystemExit) as result:
                    sanitizers.main()
            self.assertEqual(result.exception.code, 2)
            self.assertIn('unreadable compiler version', error.getvalue())

    def test_other_compiler_site_is_identified_but_reference_still_fails(self):
        site = dict(sanitizer='address', kind='strcpy-param-overlap', file='g2core/config.cpp', line=605)
        known = dict(programs=['one'], sites=[], baseline_reports=[],
                     sites_reported_by_other_compilers=[dict(site, finding=44, reported_by='g++ 16.2')])
        for judged in (False, True):
            actual = dict(programs=['one'], reports=[dict(site, program='one')])
            output = io.StringIO()
            with contextlib.redirect_stdout(output):
                self.assertEqual(sanitizers.compare(known, actual, reference_compiler=judged), int(judged))
            delta = actual['site_deltas'][0]
            self.assertEqual(delta['change'], 'ADDED' if judged else 'KNOWN_OTHER_COMPILER')
            self.assertEqual('ADDED SITE' in output.getvalue(), judged)
            if not judged:
                self.assertIn('KNOWN FROM g++ 16.2', output.getvalue())
                self.assertEqual(delta['finding'], 44)
                self.assertEqual(delta['reported_by'], 'g++ 16.2')
            self.assertEqual(len(actual['reports']), 1)
            self.assertEqual(len(actual['program_deltas']), 1)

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
        site = dict(sanitizer='address', kind='bad', file='g2core/a.cpp', line=1)
        entry = dict(site, program='one')
        clean = dict(programs=['one'], sites=[], baseline_reports=[])
        known = dict(programs=['one'], sites=[dict(site, finding=15)], baseline_reports=[entry])
        self.assertEqual(sanitizers.compare(clean, dict(programs=['one'], reports=[])), 0)
        self.assertEqual(sanitizers.compare(clean, dict(programs=['one'], reports=[entry])), 1)
        self.assertEqual(sanitizers.compare(known, dict(programs=['one'], reports=[])), 1)
        self.assertEqual(sanitizers.compare(clean, dict(programs=[], reports=[])), 1)

    def test_program_variation_is_recorded_but_site_identity_is_the_gate(self):
        site = dict(sanitizer='undefined', kind='invalid-value', file='g2core/planner.cpp', line=375)
        known = dict(programs=['one', 'two'], sites=[dict(site, finding=15)],
                     baseline_reports=[dict(site, program='one')])
        actual = dict(programs=['one', 'two'], reports=[dict(site, program='two')])
        self.assertEqual(sanitizers.compare(known, actual), 0)
        self.assertEqual(len(actual['program_deltas']), 2)
        self.assertEqual(actual['site_deltas'], [])

    def test_process_failure_without_report_cannot_be_clean(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            (root / 'summary.json').write_text(json.dumps(dict(programs=[dict(program='one', status=1)])))
            (root / 'one.stderr.txt').write_text('')
            report = sanitizers.inventory(root)
            self.assertEqual(report['reports'][0]['kind'], 'exit-without-diagnostic')

class UnreadableCompilerVersion(unittest.TestCase):
    def test_empty_or_malformed_version_is_an_error(self):
        reference = {"name": "g++", "major": 14}
        for bad in ("", "   ", "g++", ".2.0"):
            with self.assertRaises(ValueError):
                sanitizers.same_compiler(reference, bad)
        self.assertTrue(sanitizers.same_compiler(reference, "14.2.0"))
        self.assertFalse(sanitizers.same_compiler(reference, "16.2.1"))
        self.assertFalse(sanitizers.same_compiler(reference, None))

