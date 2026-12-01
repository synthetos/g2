<!-- SPDX-License-Identifier: GPL-2.0-only -->
<!-- Copyright (c) 2026 Riley Porter -->

# Corpus coverage measurement

Baseline: simulator `e9ee545b`, unmodified g2core `e524b502`; 58 corpus programs, common setup, GNU gcov 16.2.1, `-O0 --coverage`, four independent workers. No new corpus programs were added. Counters are isolated per program and merged after execution; rerunning into existing counters is rejected.

All 58 programs complete. The 28 compiled g2core `.cpp` files cover **4,858 / 5,976 unique executable source lines (81.29%)** and **2,055 / 2,960 conditional CFG edges taken (69.43%)**. Including instrumented g2core headers gives **5,286 / 6,742 lines (78.40%)**, **2,208 / 3,292 edges (67.07%)**. Host adapters and standard-library code are excluded.

Line identities are `(source file, line number)`, unioned across function/template entries. Edge identities additionally include function and CFG endpoints. The independent earlier measurement reported 81.5% of 6,084 line entries: its extra 108 entries are duplicate/template entries in `config_app.cpp` (325 versus 229 unique lines) and `gpio.cpp` (144 versus 132). All other `.cpp` denominators and the entire branch result agree.

## Reproduce and inspect

```sh
make -C sim -j4 coverage
python3 sim/scripts/coverage.py --no-build --jobs 4
```

Open `sim/build-coverage/results/html/index.html`. `summary.json` contains per-file totals; `merged.json` contains line, edge and function counters; `profiles/<program>/coverage.json` and raw gcov files preserve attribution. HTML highlights missed lines and gives taken/total edges at each line. Use a fresh `--output` for another run, or `--report-only` to render existing counters. No Python packages beyond the standard library are needed. This optional target never runs in the PR gate.

## Build effects

The initial `83cb63fe` measurement had seven recording differences at `-O0`: six arc programs
used host `sinf`/`cosf` because only the compiler-merged `sincosf` call was wrapped. The simulator
fix in `e9ee545b` routes all three call forms to the same kernels and adds an object-import guard.
The complete 58-program coverage run was repeated with that fix: every line/branch total reported
here is unchanged. The optimized run remains 58/58 byte-exact. The standalone unoptimized run is
57/58 byte-exact; only `tinyg2/test_008_json` differs, returning `s1,0,22` instead of `squares`
on the nested message path (finding 44). No motion source or committed recording changed.
This is structural coverage, not proof that undefined behavior agrees across build settings.

## Per-source totals

| g2core source | Executable lines hit/total | Conditional edges taken/total |
|---|---:|---:|
| `alarm.cpp` | 69/74 (93.24%) | 15/32 (46.88%) |
| `canonical_machine.cpp` | 772/927 (83.28%) | 242/346 (69.94%) |
| `config.cpp` | 228/311 (73.31%) | 87/148 (58.78%) |
| `config.h` | 9/9 (100.00%) | 4/4 (100.00%) |
| `config_app.cpp` | 202/229 (88.21%) | 56/72 (77.78%) |
| `controller.cpp` | 155/189 (82.01%) | 101/140 (72.14%) |
| `coolant.cpp` | 60/80 (75.00%) | 22/33 (66.67%) |
| `cycle_feedhold.cpp` | 301/408 (73.77%) | 100/181 (55.25%) |
| `cycle_homing.cpp` | 143/204 (70.10%) | 38/100 (38.00%) |
| `cycle_jogging.cpp` | 66/67 (98.51%) | 20/24 (83.33%) |
| `cycle_probing.cpp` | 122/144 (84.72%) | 34/48 (70.83%) |
| `device/esc_spindle/esc_spindle.h` | 146/211 (69.19%) | 63/106 (59.43%) |
| `encoder.cpp` | 16/20 (80.00%) | 4/6 (66.67%) |
| `gcode.h` | 20/20 (100.00%) | 2/2 (100.00%) |
| `gcode_parser.cpp` | 383/402 (95.27%) | 316/364 (86.81%) |
| `gpio.cpp` | 66/132 (50.00%) | 2/4 (50.00%) |
| `gpio.h` | 90/228 (39.47%) | 31/120 (25.83%) |
| `help.cpp` | 30/31 (96.77%) | 0/0 (—) |
| `json_parser.cpp` | 259/288 (89.93%) | 157/210 (74.76%) |
| `kinematics.cpp` | 12/14 (85.71%) | 3/4 (75.00%) |
| `kinematics.h` | 2/7 (28.57%) | 0/0 (—) |
| `kinematics_cartesian.h` | 43/70 (61.43%) | 20/42 (47.62%) |
| `persistence.cpp` | 12/16 (75.00%) | 4/8 (50.00%) |
| `plan_arc.cpp` | 159/167 (95.21%) | 100/114 (87.72%) |
| `plan_exec.cpp` | 302/333 (90.69%) | 175/202 (86.63%) |
| `plan_line.cpp` | 198/213 (92.96%) | 101/120 (84.17%) |
| `plan_zoid.cpp` | 183/191 (95.81%) | 66/78 (84.62%) |
| `planner.cpp` | 237/285 (83.16%) | 84/118 (71.19%) |
| `planner.h` | 49/49 (100.00%) | 2/2 (100.00%) |
| `report.cpp` | 200/281 (71.17%) | 79/132 (59.85%) |
| `report.h` | 0/0 (—) | 0/0 (—) |
| `safety_manager.cpp` | 4/4 (100.00%) | 0/0 (—) |
| `safety_manager.h` | 41/65 (63.08%) | 18/42 (42.86%) |
| `spindle.cpp` | 168/212 (79.25%) | 40/88 (45.45%) |
| `spindle.h` | 5/53 (9.43%) | 0/0 (—) |
| `stepper.cpp` | 346/475 (72.84%) | 127/218 (58.26%) |
| `stepper.h` | 9/40 (22.50%) | 0/0 (—) |
| `text_parser.cpp` | 105/120 (87.50%) | 56/75 (74.67%) |
| `util.cpp` | 60/159 (37.74%) | 26/95 (27.37%) |
| `util.h` | 14/14 (100.00%) | 13/14 (92.86%) |

## Outside this build

`main.cpp`, `xio.cpp`, `temperature.cpp`, `pwm.cpp` and `marlin_compatibility.cpp` are not compiled. Board/Motate drivers, physical USB/serial queues, interrupt priorities, real pin/SPI/PWM behavior, heaters/thermal control, SD/NVM persistence back-ends and non-Cartesian kinematics are outside this measurement, not zero-percent entries in its denominator. `persistence.cpp` is compiled but its backend pointer is null: only the no-backend path runs. `kinematics_cartesian.h` is measured; other kinematics are compile-time alternatives. The host motor and input stand-ins exercise g2core callers, not the physical drivers they replace.

Coverage does not imply correctness: a recording can preserve a known defect, and executing an error check without taking its rejecting branch leaves that failure mode untested. See [the ranked behavior gaps](coverage-gaps.md) and [legacy-program measurements](coverage-legacy.md).
