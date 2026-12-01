# SPDX-License-Identifier: GPL-2.0-only
# Copyright (c) 2026 Riley Porter
"""Streaming join and lifecycle checks, including settings changes sharing a prep tick."""
import json
from pathlib import Path
import tempfile
import unittest

from limits_core import Metadata, scan
from limits_time import duration
from test_limits import settings


class StreamTest(unittest.TestCase):
    def test_symmetry_accepts_startup_but_rejects_command_errors(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp)/"time.jsonl"
            rows = [dict(t="header"),
                    dict(t="tx", s=json.dumps(dict(r=dict(fv=.99, msg="Loading configs from EEPROM"), f=[1, 15, 1]))),
                    dict(t="seg", dt=1/60), dict(t="end")]
            path.write_text("".join(json.dumps(row)+"\n" for row in rows))
            self.assertAlmostEqual(duration(path), 1)
            rows.insert(2, dict(t="tx", s=json.dumps(dict(r={}, f=[1, 157, 1]))))
            path.write_text("".join(json.dumps(row)+"\n" for row in rows))
            with self.assertRaisesRegex(ValueError, "rejected"):
                duration(path)

    def fixture(self, root, changed=True, cancelled=False):
        old = dict(settings(), t="settings", k=0, before_record=0)
        new = dict(settings(), t="settings", k=10, before_record=2)
        for axis in new["axes"]:
            axis["jerk_max"] = 2000
        main = [dict(t="header"), dict(t="seg", k=10, st=[10, 0, 0, 0, 0, 0], v0=0, v1=150),
                dict(t="seg", k=10, st=[0, 10, 0, 0, 0, 0], v0=150, v1=0), dict(t="end", k=30)]
        meta = [dict(t="meta_header", version=1), old]
        for ordinal in (1, 2):
            if ordinal == 2 and changed:
                meta.append(new)
            meta += [dict(t="planner", record=ordinal, motion_profile=0,
                          unit=[1, 0, 0, 0, 0, 0] if ordinal == 1 else [0, 1, 0, 0, 0, 0],
                          position_steps=[0]*6 if ordinal == 1 else [10, 0, 0, 0, 0, 0]),
                     dict(t="lifecycle", record=ordinal, block=ordinal,
                          state="cancelled" if cancelled and ordinal == 2 else "completed",
                          load_k=None if cancelled and ordinal == 2 else (ordinal-1)*10,
                          end_k=ordinal*10, duration_ticks=10)]
        for path, rows in ((root/"main.jsonl", main), (root/"meta.jsonl", meta)):
            path.write_text("".join(json.dumps(row)+"\n" for row in rows))
        return root/"main.jsonl", root/"meta.jsonl"

    def test_same_tick_settings_use_record_order(self):
        with tempfile.TemporaryDirectory() as tmp:
            paths = self.fixture(Path(tmp))
            metadata = Metadata(paths[1])
            self.assertEqual(metadata.segment(1)[0]["axes"][0]["jerk_max"], 1000)
            self.assertEqual(metadata.segment(2)[0]["axes"][0]["jerk_max"], 2000)
            result = scan("changed", *paths)
            self.assertEqual(result["indeterminate"], 2)  # junction, then stop
            self.assertTrue(all(v["check"] == "I" for v in result["violations"]))
            paths = self.fixture(Path(tmp), changed=False)
            self.assertEqual(len(scan("unchanged", *paths)["violations"]), 2)

    def test_wrong_block_identity_cannot_hide_a_corner(self):
        with tempfile.TemporaryDirectory() as tmp:
            main, meta = self.fixture(Path(tmp), changed=False)
            rows = [json.loads(line) for line in meta.read_text().splitlines()]
            for row in rows:
                if row['t'] == 'lifecycle':
                    row['block'] = 1
                if row['t'] == 'planner':
                    row['unit'] = [1, 0, 0, 0, 0, 0]
            meta.write_text(''.join(json.dumps(row)+'\n' for row in rows))
            with self.assertRaisesRegex(ValueError, 'step-derived corner'):
                scan('hidden_corner', main, meta)

    def test_change_after_last_preparation_still_marks_stop(self):
        with tempfile.TemporaryDirectory() as tmp:
            main, meta = self.fixture(Path(tmp), changed=False)
            changed = dict(settings(), t='settings', k=15, before_record=3)
            changed['jt'] *= 2
            with meta.open('a') as stream:
                stream.write(json.dumps(changed)+'\n')
            result = scan('late_change', main, meta)
            self.assertEqual([(v['check'], v['phase']) for v in result['violations']],
                             [('A', 'junction'), ('A', 'junction'), ('I', 'stop')])

    def test_microscopic_direction_variation_uses_existing_speed_allowance(self):
        with tempfile.TemporaryDirectory() as tmp:
            main, meta = self.fixture(Path(tmp), changed=False)
            rows = [json.loads(line) for line in meta.read_text().splitlines()]
            for row in rows:
                if row['t'] == 'lifecycle':row['block'] = 1
                if row['t'] == 'planner':row['unit'] = [1, 0, 0, 0, 0, 0]
            meta.write_text(''.join(json.dumps(row)+'\n' for row in rows))
            rows = [json.loads(line) for line in main.read_text().splitlines()]
            rows[2]['st'] = [10, 1e-7, 0, 0, 0, 0]
            main.write_text(''.join(json.dumps(row)+'\n' for row in rows))
            result = scan('microscopic', main, meta)
            self.assertEqual(result['violations'], [])
            self.assertEqual(result['direction_noise']['segments'], 0)

    def test_block23_sized_noise_passes_and_is_counted(self):
        with tempfile.TemporaryDirectory() as tmp:
            main, meta = self.fixture(Path(tmp), changed=False)
            rows = [json.loads(line) for line in main.read_text().splitlines()]
            rows[1].update(st=[24971.53088, -3923.14124, 0, 0, 0, 0], v1=600)
            rows[2].update(st=[2.4765625, -.388763428, 0, 0, 0, 0], v0=600)
            main.write_text(''.join(json.dumps(row)+'\n' for row in rows))
            rows = [json.loads(line) for line in meta.read_text().splitlines()]
            for row in rows:
                if row['t'] == 'settings':
                    row['motors'][0]['steps_per_unit'] = 1280
                    row['motors'][1]['steps_per_unit'] = 40
                if row['t'] == 'lifecycle':row['block'] = 1
                if row['t'] == 'planner':
                    row['unit'] = [.195090085, -.98078531, 0, 0, 0, 0]
                    row['position_steps'] = ([12708.127-24971.53088, 31.936821+3923.14124, 0, 0, 0, 0]
                                             if row['record'] == 1 else [12708.127, 31.936821, 0, 0, 0, 0])
            meta.write_text(''.join(json.dumps(row)+'\n' for row in rows))
            result = scan('block23_noise', main, meta)
            self.assertEqual(result['violations'], [])
            self.assertEqual(result['direction_noise']['segments'], 1)
            self.assertLess(result['direction_noise']['worst']['excess'], .04)

    def test_cancelled_segment_is_not_executed(self):
        with tempfile.TemporaryDirectory() as tmp:
            result = scan("cancelled", *self.fixture(Path(tmp), changed=False, cancelled=True))
            self.assertEqual(result["cancelled"], 1)
            self.assertEqual([(v["check"], v["phase"]) for v in result["violations"]], [("C", "stop")])

    def test_truncated_metadata_fails_loudly(self):
        with tempfile.TemporaryDirectory() as tmp:
            main, meta = self.fixture(Path(tmp))
            lines = meta.read_text().splitlines()
            meta.write_text("\n".join(lines[:-1])+"\n")
            with self.assertRaisesRegex(ValueError, "metadata"):
                scan("missing", main, meta)


if __name__ == "__main__":
    unittest.main()
