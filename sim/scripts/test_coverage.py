# SPDX-License-Identifier: GPL-2.0-only
# Copyright (c) 2026 Riley Porter
"""Coverage identities must union inline copies without losing unexecuted branches."""
import gzip
import json
from pathlib import Path
import tempfile
import unittest

import coverage as measurement


class CoverageMerge(unittest.TestCase):
    def test_inline_copies_union_lines_and_edges_and_exclude_host(self):
        with tempfile.TemporaryDirectory() as folder:
            profile = Path(folder)
            for index, count in enumerate((0, 3)):
                source = dict(file=str(measurement.SOURCE / 'inline.h'),
                    functions=[dict(name='_Z1fv', demangled_name='f()', start_line=1,
                                    end_line=3, execution_count=count)],
                    lines=[dict(line_number=2, count=count, function_name='_Z1fv', branches=[
                        dict(source_block_id=2, destination_block_id=3, fallthrough=True,
                             throw=False, count=count),
                        dict(source_block_id=2, destination_block_id=4, fallthrough=False,
                             throw=False, count=0)])])
                host = dict(source, file=str(measurement.ROOT / 'host/src/main.cpp'))
                with gzip.open(profile / f'{index}.gcov.json.gz', 'wt') as stream:
                    json.dump(dict(current_working_directory=str(measurement.ROOT),
                                   files=[source, host]), stream)
            data = measurement.parse_gcov(profile)
            self.assertEqual(set(data), {'inline.h'})
            self.assertEqual(measurement.counts(data['inline.h']),
                             dict(lines=1, lines_hit=1, branches=2, branches_hit=1))
            self.assertEqual(data['inline.h']['lines'], {'2': 3})
            self.assertEqual(data['inline.h']['functions']['_Z1fv']['count'], 3)
