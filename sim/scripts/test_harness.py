# SPDX-License-Identifier: GPL-2.0-only
# Copyright (c) 2026 Riley Porter
"""Tests for the g2core simulator's own code (run: python3 -m unittest discover scripts; needs the built simulator).

- recordings.py helpers (summaries, compressed recordings);
- check_hardware_constants.py parsing;
- the simulator binary's output format and input model, end to end on tiny programs.
"""
import gzip
import json
import os
import re
import struct
import subprocess
import tempfile
import unittest
from pathlib import Path

import check_hardware_constants as hwc
import toolpath  # noqa: F401  (must precede the tools imports)
import recordings

SETUP = recordings.SETUP
TRACE_BINARY = Path(os.environ["G2CORE_SIM_TRACES"]) if "G2CORE_SIM_TRACES" in os.environ else None


def run_program(text: str) -> list[dict]:
    """Run a G-code program through the simulator; return the output records."""
    with tempfile.TemporaryDirectory() as d:
        prog, out = Path(d) / "p.gcode", Path(d) / "out.jsonl"
        prog.write_text(text)
        rc = subprocess.run([str(recordings.BINARY), str(prog), "--setup", str(SETUP), "--out", str(out),
                             "--max-seconds", "120"], stderr=subprocess.DEVNULL).returncode
        assert rc == 0, f"simulator exit {rc}"
        return [json.loads(line) for line in out.read_text().splitlines()]


def stats(records: list[dict]) -> list[int]:
    """Machine states (stat) from status reports, in order."""
    out = []
    for r in records:
        if r["t"] == "tx" and '"stat":' in r["s"]:
            out.append(int(r["s"].split('"stat":')[1].split("}")[0].split(",")[0]))
    return out


class RecordingHelpers(unittest.TestCase):
    def test_golden_files_round_trip_and_are_reproducible(self):
        with tempfile.TemporaryDirectory() as d:
            a, b = Path(d) / "a.jsonl.gz", Path(d) / "b.jsonl.gz"
            recordings.write_recording(a, b'{"t":"end"}\n')
            recordings.write_recording(b, b'{"t":"end"}\n')
            self.assertEqual(recordings.read_recording(a), b'{"t":"end"}\n')
            self.assertEqual(a.read_bytes(), b.read_bytes(), "gzip must not embed a timestamp")
            self.assertEqual(gzip.decompress(a.read_bytes()), b'{"t":"end"}\n')

    def test_summarize_counts_segments_errors_and_time(self):
        with tempfile.TemporaryDirectory() as d:
            p = Path(d) / "x.jsonl"
            p.write_text("\n".join(json.dumps(r) for r in [
                {"t": "header", "harness": 1, "board": "gquintic-g", "dda_hz": 400000}, {"t": "seg", "k": 1}, {"t": "seg", "k": 2},
                {"t": "tx", "k": 3, "s": '{"r":{},"f":[1,0,5]}'},
                {"t": "tx", "k": 4, "s": '{"r":{},"f":[1,100,5]}'},
                {"t": "end", "k": 800000, "steps": [1, 2], "pos": [0, 0], "hash": []}]) + "\n")
            s = recordings.summarize(p)
            self.assertEqual((s["segments"], s["errors"], s["machine_s"], s["steps"]), (2, 1, 2.0, [1, 2]))


class HardwareConstants(unittest.TestCase):
    def test_defines_keeps_every_branch_value(self):
        d = hwc.defines("#if A\n#define X 5  // five\n#else\n#define X 6\n#endif\n#define Y ((float)0.5)\n")
        self.assertEqual(d["X"], ["5", "6"])
        self.assertEqual(d["Y"], ["((float)0.5)"])

    def test_check_reports_mismatches(self):
        self.assertEqual(hwc.check("#define A 1\n", "#define A 1\n", ["A"]), [])
        self.assertTrue(hwc.check("#define A 2\n", "#define A 1\n", ["A"]))
        self.assertTrue(hwc.check("", "#define A 1\n", ["A"]))

    def test_real_files_match(self):
        self.assertEqual(hwc.main(), 0)


@unittest.skipUnless(recordings.BINARY.exists(), "build the simulator first (make)")
class HarnessEndToEnd(unittest.TestCase):
    def test_normal_binary_rejects_optional_trace_flags(self):
        result = subprocess.run([str(recordings.BINARY), str(SETUP), "--trace-planner", "unused.jsonl"],
                                capture_output=True, text=True)
        self.assertEqual(result.returncode, 2)
        self.assertIn("make -C sim traces", result.stderr)

    def test_every_line_is_json_with_a_header_and_an_end(self):
        recs = run_program("G21 G90\nG1 X10 F600\n")
        self.assertEqual(recs[0]["t"], "header")
        self.assertEqual(recs[0]["setup"], "_setup.gcode")
        self.assertEqual(recs[-1]["t"], "end")
        self.assertEqual(recs[-1]["pos"][0], 12800)          # 10 mm at the default 1280 steps/mm

    def test_short_moves_keep_a_residual_error_below_the_correction_threshold(self):
        # g2core corrects following error only above 2 steps, so a 1 mm move ends 1-2 steps past target
        # (docs/simulator.md, findings); a following move pulls it back in.
        self.assertEqual(run_program("G21 G90\nG1 X1 F600\n")[-1]["pos"][0], 1282)
        self.assertEqual(run_program("G21 G90\nG1 X1 F600\nG1 X2\n")[-1]["pos"][0], 2560)

    def test_runs_are_deterministic(self):
        text = "G21 G90\nG2 X5 Y0 I2.5 J0 F800\nS1000 M3\nG1 X0\nM5\n"
        self.assertEqual(run_program(text), run_program(text))

    def test_timed_feedhold_and_resume(self):
        recs = run_program("G21 G90\nG1 X50 F1000\n;@800 !\n;@1600 ~\n")  # 50 mm: ends exact
        s = stats(recs)
        self.assertIn(6, s, "feedhold (stat 6) should appear")          # held
        self.assertGreater(s.index(5, s.index(6)), s.index(6), "runs again (stat 5) after the hold")
        self.assertEqual(recs[-1]["pos"][0], 50 * 1280)                 # completes the move

    def test_resume_barrier_waits_for_a_flush(self):
        # without a flush, lines after ;@resume are never sent, and the run still ends
        recs = run_program("G21 G90\nG1 X10 F600\n;@resume\nG1 X20\n")
        self.assertEqual(recs[-1]["pos"][0], 12800)

    def test_percent_line_flushes_even_outside_a_hold(self):
        # xio.cpp only treats % as a control *character* during a hold, but the controller flushes on any line
        # that starts with % (controller.cpp _dispatch_kernel), dropping the unread lines
        recs = run_program("G21 G90\n%\nG1 X10 F600\n")
        self.assertEqual(recs[-1]["pos"][0], 0)

    def test_replies_are_escaped_json_strings(self):
        recs = run_program('{"sr":null}\n')
        replies = [r["s"] for r in recs if r["t"] == "tx"]
        self.assertTrue(any('"sr"' in s for s in replies))
        for s in replies:
            json.loads(s)  # each reply is itself valid JSON once unescaped


def run_traced(text: str, option: str = "--trace-parser") -> list[dict]:
    """Run a program with a trace option; return the trace records."""
    with tempfile.TemporaryDirectory() as d:
        prog, out, trace = Path(d) / "p.gcode", Path(d) / "out.jsonl", Path(d) / "t.jsonl"
        prog.write_text(text)
        rc = subprocess.run([str(TRACE_BINARY), str(prog), "--setup", str(SETUP), "--out", str(out),
                             option, str(trace), "--max-seconds", "120"], stderr=subprocess.DEVNULL).returncode
        assert rc == 0, f"simulator exit {rc}"
        return [json.loads(line) for line in trace.read_text().splitlines()]


@unittest.skipUnless(TRACE_BINARY and TRACE_BINARY.exists(), "optional: make traces and set G2CORE_SIM_TRACES")
class ParserTrace(unittest.TestCase):
    def test_lines_calls_and_returns_are_recorded_in_order(self):
        recs = run_traced("G1 X1 F600\n")
        line = recs.index({"t": "line", "s": "G1 X1 F600", "frm": 1})
        calls = [r["f"] for r in recs[line:] if r["t"] == "call"]
        self.assertEqual(calls[:4], ["cm_parse_clear", "cm_is_alarmed", "cm_get_motion_mode", "cm_set_feed_rate"])
        feed = next(r for r in recs[line:] if r.get("f") == "cm_straight_feed")
        self.assertEqual(feed["a"], [[1, 0, 0, 0, 0, 0], [True] + [False] * 5, 0])
        self.assertEqual(recs[-1], {"t": "ret", "r": 0})

    def test_g80_direct_write_is_a_set_record(self):
        recs = run_traced("G1 X1 F600\nG80\n")
        self.assertIn({"t": "set", "f": "gm.motion_mode", "v": 4}, recs)

    def test_calls_made_by_the_canonical_machine_are_not_recorded(self):
        recs = run_traced("G1 X1 F600\n")
        self.assertFalse([r for r in recs if r.get("f", "").startswith("mp_")])

    def test_floats_round_trip_exactly(self):
        recs = run_traced("G1 X0.1 F600\n")
        feed = next(r for r in recs if r.get("f") == "cm_straight_feed")
        self.assertEqual(struct.unpack("f", struct.pack("f", feed["a"][0][0]))[0],
                         struct.unpack("f", struct.pack("f", 0.1))[0])


@unittest.skipUnless(TRACE_BINARY and TRACE_BINARY.exists(), "optional: make traces and set G2CORE_SIM_TRACES")
class CanonicalMachineTrace(unittest.TestCase):
    def test_first_record_is_the_full_state_and_entries_balance(self):
        recs = run_traced("G1 X1 F600\n", "--trace-cm")
        self.assertEqual(recs[0]["t"], "sync")
        self.assertIn("gmx.position", recs[0]["d"])
        depth = 0
        for r in recs:
            depth += r["t"] == "enter"
            depth -= r["t"] == "exit"
            self.assertIn(depth, (0, 1))
            if r["t"] == "call":
                self.assertEqual(depth, 1, "calls out only appear inside an entry")
        self.assertEqual(depth, 0)

    def test_a_move_records_mp_aline_with_the_gcode_state_and_the_position_change(self):
        recs = run_traced("G1 X2 F600\n", "--trace-cm")
        i = next(k for k, r in enumerate(recs) if r.get("f") == "cm_straight_feed")
        aline = next(r for r in recs[i:] if r.get("f") == "mp_aline")
        self.assertEqual(aline["a"][0]["target"][:3], [2, 0, 0])
        self.assertEqual(aline["a"][0]["feed_rate"], 600)
        exit_ = next(r for r in recs[i:] if r["t"] == "exit")
        self.assertEqual(exit_["d"]["gmx.position"][:3], [2, 0, 0])

    def test_queued_commands_name_their_callback_and_record_only_set_values(self):
        recs = run_traced("T2\nM6\nG28.3 X0\n", "--trace-cm")
        queued = [r["a"] for r in recs if r.get("f") == "mp_queue_command"]
        self.assertIn(["_exec_select_tool", [2], None], queued)
        self.assertIn(["_exec_change_tool", None, None], queued)
        origin = next(a for a in queued if a[0] == "_exec_absolute_origin")
        self.assertEqual(origin[1], [0, None, None, None, None, None])


def expand(recs: list[dict]) -> list[dict]:
    """Planner trace with repeat records expanded into entry groups (ticks recomputed)."""
    groups, cur, out = [], [], []
    for r in recs:
        if r["t"] == "repeat":
            block = groups[-r["p"]:]
            ticks = [g[[x["t"] for x in g].index("enter")]["k"] for g in groups[-r["p"] - 1:]]
            deltas = [b - a for a, b in zip(ticks, ticks[1:])]
            k = ticks[-1]
            for i in range(r["n"]):
                g = [dict(x) for x in block[i % r["p"]]]
                k += deltas[i % r["p"]]
                for x in g:
                    if x["t"] == "enter":
                        x["k"] = k
                groups.append(g)
                out.extend(g)
            continue
        cur.append(r)
        out.append(r)
        if r["t"] == "exit":
            groups.append(cur)
            cur = []
    return out


@unittest.skipUnless(TRACE_BINARY and TRACE_BINARY.exists(), "optional: make traces and set G2CORE_SIM_TRACES")
class PlannerTrace(unittest.TestCase):
    def test_entries_have_ticks_and_segments_match_the_golden(self):
        with tempfile.TemporaryDirectory() as d:
            prog, out, tr = Path(d) / "p.gcode", Path(d) / "out.jsonl", Path(d) / "t.jsonl"
            prog.write_text("G1 X3 F600\nG1 Y2\n")
            subprocess.run([str(TRACE_BINARY), str(prog), "--setup", str(SETUP), "--out", str(out),
                            "--trace-planner", str(tr)], check=True, stderr=subprocess.DEVNULL)
            recs = expand([json.loads(x) for x in tr.read_text().splitlines()])
            golden = [json.loads(x) for x in out.read_text().splitlines()]
        self.assertFalse([r for r in recs if r["t"] == "warn"])
        enters = [r for r in recs if r["t"] == "enter"]
        self.assertTrue(all(isinstance(r["k"], int) for r in enters))
        self.assertEqual([r["k"] for r in enters], sorted(r["k"] for r in enters))
        segs = [r["a"] for r in recs if r.get("f") == "st_prep_line"]
        gsegs = [r for r in golden if r["t"] == "seg"]
        self.assertEqual(len(segs), len(gsegs))
        self.assertEqual(segs[0][2], gsegs[0]["st"])  # same steps as the reference's first segment

    def test_polling_is_run_length_encoded(self):
        recs = run_traced("G1 X5 F600\n", "--trace-planner")
        self.assertTrue(any(r["t"] == "repeat" for r in recs))
        names = {r["f"] for r in recs if r["t"] == "enter"}
        self.assertTrue({"mp_aline", "mp_exec_move", "mp_planner_callback", "mp_forward_plan"} <= names)


@unittest.skipUnless(TRACE_BINARY and TRACE_BINARY.exists(), "optional trace tooling")
class TraceGenerator(unittest.TestCase):
    def test_return_types_come_from_the_headers(self):
        import gen_traces as gen
        self.assertEqual(gen.return_type("cm_dwell"), "int")
        self.assertEqual(gen.return_type("cm_program_end"), "void")
        self.assertEqual(gen.return_type("mp_get_runtime_velocity"), "float")
        self.assertEqual(gen.return_type("nv_add_object"), "ptr")

    @unittest.skipUnless((recordings.ROOT / "build-traces" / "canonical_machine.o").exists(), "build first")
    def test_sets_cover_the_seams(self):
        import gen_traces as gen
        funcs, roles = gen.sets()
        names = {f[0] for f in funcs.values()}
        for n in ("cm_straight_feed", "cm_set_model_target", "mp_aline", "mp_dwell", "json_parser", "mp_exec_move",
                  "mp_forward_plan", "en_read_encoder"):
            self.assertIn(n, names)
        self.assertNotIn("cm_get_machine_state", {funcs[m][0] for m in roles["cm_entry"] if m in funcs})
        self.assertNotIn("mp_get_r", {funcs[m][0] for m in roles["pl_entry"] if m in funcs})
        self.assertTrue(all(roles.values()))


if __name__ == "__main__":
    unittest.main()
