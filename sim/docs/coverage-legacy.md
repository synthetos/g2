<!-- SPDX-License-Identifier: GPL-2.0-only -->
<!-- Copyright (c) 2026 Riley Porter -->

# The 45 unused TinyG2 programs

The source is TinyG2 history at `1bd18f9bdef7beed6fb7c5b8f7616e0655bdff08`, the parent of removal commit `16e91f89`. Its 46 headers under `TinyG2/tests` and `TinyG2/tests/gcode` convert with `scripts/import_tinyg2.py` into 70 G-code programs. All 25 currently selected TinyG2 programs match those conversions byte-for-byte, leaving **45**, not the previously documented 49. No other source for four additional programs was found. None of these candidates was added to the committed corpus.

The candidates were measured with common setup and four workers, separately from the 58-program baseline, on simulator `83cb63fe` (before the separate sine/cosine wrapper fix). The complete fixed-wrapper baseline repeats the same line/branch totals. Times are observed wall seconds per program, with concurrency, not portable runtime guarantees. O2 is the normal build; O0 is the gcov build. A nonzero firmware error reply is not a process failure. “Complete” means the simulator finished, not that every requested move succeeded.

Across all 45 candidates, the union adds only **20 unique `.cpp` source lines and 15 conditional edges** beyond the original baseline. Each row below is an independent delta against that baseline, so the rows overlap and must not be summed. 44 programs complete; `test_009_inverse_time` hits the 1,800 simulated-second cap in both builds. Its listed wall time is a capped run, not a full-program cost.

| Candidate | Result | O2 seconds | O0 + gcov seconds | New lines / edges | Added behavior |
|---|---|---:|---:|---:|---|
| `gcode_boxes_400mm` | complete | 0.87 | 2.67 | 0 / 0 | No additional line or edge; geometry may still differ. |
| `gcode_braid2d__braid2d_part2` | complete | 0.61 | 3.68 | 1 / 1 | Zero-feed rejection in straight_feed. |
| `gcode_braid2d__gcode_file` | complete | 3.07 | 10.50 | 0 / 0 | No additional line or edge; geometry may still differ. |
| `gcode_braid_short` | complete | 1.72 | 10.09 | 2 / 1 | Single-segment acceleration head. |
| `gcode_braid_short_001` | complete | 2.67 | 10.90 | 0 / 0 | No additional line or edge; geometry may still differ. |
| `gcode_braid_short_002` | complete | 2.67 | 12.76 | 0 / 0 | No additional line or edge; geometry may still differ. |
| `gcode_circles2` | complete | 1.32 | 4.32 | 0 / 1 | New branch only; no new executable line. |
| `gcode_contraptor_circle` | complete | 1.47 | 4.68 | 0 / 0 | No additional line or edge; geometry may still differ. |
| `gcode_hacdc__hacdc` | complete | 0.76 | 3.34 | 4 / 4 | Rejected queue-flush state, single-segment deceleration tail and zoid overlap adjustment. |
| `gcode_hokanson__hokanson_02` | complete | 11.54 | 49.73 | 7 / 5 | Stepper following-error correction; dwell ending an empty planner queue. |
| `gcode_line_Xa_800mm` | complete | 0.06 | 0.21 | 0 / 0 | No additional line or edge; geometry may still differ. |
| `gcode_mudflap` | complete | 1.77 | 6.64 | 0 / 1 | New branch only; no new executable line. |
| `gcode_roadrunner` | complete | 2.22 | 10.57 | 1 / 1 | Zoid overlap adjustment; also reached by hacdc. |
| `gcode_square_pocket` | complete | 1.22 | 6.44 | 0 / 0 | No additional line or edge; geometry may still differ. |
| `gcode_star_1x1` | complete | 2.67 | 12.40 | 0 / 0 | No additional line or edge; geometry may still differ. |
| `gcode_startup_tests` | complete | 0.86 | 4.22 | 0 / 0 | No additional line or edge; geometry may still differ. |
| `gcode_straight_600mm__gcode_file` | complete | 0.26 | 1.67 | 0 / 0 | No additional line or edge; geometry may still differ. |
| `gcode_test001` | complete | 0.91 | 2.83 | 0 / 0 | No additional line or edge; geometry may still differ. |
| `gcode_test_002` | complete | 1.12 | 4.67 | 0 / 0 | No additional line or edge; geometry may still differ. |
| `gcode_tests__arc_feed_test` | complete | 1.42 | 5.03 | 0 / 0 | No additional line or edge; geometry may still differ. |
| `gcode_tests__dwell_test1` | complete | 0.71 | 2.37 | 0 / 0 | No additional line or edge; geometry may still differ. |
| `gcode_tests__dwell_test2` | complete | 0.46 | 1.63 | 6 / 4 | Stepper following-error correction (positive correction branch). |
| `gcode_tests__dwell_testMax` | complete | 5.62 | 29.61 | 1 / 1 | Dwell ending an empty planner queue. |
| `gcode_tests__g0_test2` | complete | 0.41 | 1.32 | 0 / 0 | No additional line or edge; geometry may still differ. |
| `gcode_tests__g0_test3` | complete | 0.71 | 4.02 | 0 / 0 | No additional line or edge; geometry may still differ. |
| `gcode_tests__gcode_file` | complete | 0.86 | 3.02 | 0 / 0 | No additional line or edge; geometry may still differ. |
| `gcode_tests__radius_arc_test2` | complete | 0.03 | 0.21 | 0 / 0 | No additional line or edge; geometry may still differ. |
| `gcode_tests__square_circle_test10` | complete | 0.56 | 3.47 | 0 / 0 | No additional line or edge; geometry may still differ. |
| `gcode_tests__square_circle_test100` | complete | 4.87 | 29.23 | 0 / 0 | No additional line or edge; geometry may still differ. |
| `gcode_tests__square_test10` | complete | 0.37 | 1.77 | 0 / 0 | No additional line or edge; geometry may still differ. |
| `gcode_tests__square_test2` | complete | 0.11 | 0.56 | 0 / 0 | No additional line or edge; geometry may still differ. |
| `gcode_tests__straight_feed_test` | complete | 4.72 | 28.42 | 6 / 4 | Same correction sites as dwell_test2, at greater runtime. |
| `gcode_tests__straight_feed_test2` | complete | 4.02 | 17.76 | 0 / 0 | No additional line or edge; geometry may still differ. |
| `gcode_tests__system_test` | complete | 6.92 | 35.51 | 0 / 0 | No additional line or edge; geometry may still differ. |
| `gcode_tests__system_test01` | complete | 3.72 | 13.08 | 0 / 0 | No additional line or edge; geometry may still differ. |
| `gcode_tests__system_test01a` | complete | 1.67 | 8.38 | 0 / 0 | No additional line or edge; geometry may still differ. |
| `gcode_tests__system_test02` | complete | 1.42 | 5.12 | 0 / 0 | No additional line or edge; geometry may still differ. |
| `gcode_tests__system_test03` | complete | 1.37 | 4.43 | 0 / 0 | No additional line or edge; geometry may still differ. |
| `gcode_tests__system_test04` | complete | 1.57 | 5.58 | 0 / 0 | No additional line or edge; geometry may still differ. |
| `gcode_zoetrope` | complete | 3.32 | 13.50 | 0 / 0 | No additional line or edge; geometry may still differ. |
| `test_002_homing` | complete | 0.03 | 0.11 | 5 / 2 | Z-axis selection and per-axis homing setup; no simulated switch schedule, so not a complete successful multi-axis home. |
| `test_003_squares` | complete | 3.07 | 9.48 | 0 / 0 | No additional line or edge; geometry may still differ. |
| `test_006_feedhold` | complete | 0.16 | 0.47 | 0 / 0 | No additional line or edge; geometry may still differ. |
| `test_009_inverse_time` | simulation cap | 57.77 | 218.18 | 0 / 0 | Incomplete: reaches the 1,800 simulated-second cap; no added line/branch before that cap. |
| `test_050_mudflap` | complete | 2.52 | 8.64 | 0 / 0 | No additional line or edge; geometry may still differ. |

## What to reuse

Prefer short focused reproducers of the missing branches over a bulk import. `gcode_braid_short` offers a single-segment acceleration example; `gcode_hacdc__hacdc` offers a single-segment deceleration/overlap example. Reduce those to targeted programs with endpoint and profile checks. `gcode_tests__dwell_test2` reaches following-error correction that the main corpus misses; inspect why the error accumulated and assert signed target accuracy before adopting it. The homing candidate shows why source coverage is not enough: it selects Z/Y as well as X but has no scheduled switch events to demonstrate successful homing. A new explicit axis/switch test is preferable.

Large drawing programs buy little extra branch coverage. Keep them as optional stress candidates if geometry diversity is itself the purpose; do not treat their names or length as evidence of a new safety property. The capped inverse-time program should be reduced to a bounded case rather than silently increasing the time limit.

## Reproduce the source set

Extract `TinyG2/tests` from the named historical commit into a separate directory, then run:

```sh
python3 sim/scripts/import_tinyg2.py path/to/TinyG2 path/to/converted
```

Remove from that candidate directory only the 25 files whose names and contents match `sim/corpus/tinyg2/`; keep the comparison as provenance. Run `coverage.py --corpus path/to/candidates --output sim/build-coverage/extras` for isolated per-program counters. The standard setup still comes from `sim/corpus/_setup.gcode`. For normal-runtime measurements, run each candidate through `sim/build/g2core-sim` with that setup and the same `--max-seconds 1800` limit. Counters, main output and stderr are artifacts, not committed references.
