<!-- SPDX-License-Identifier: GPL-2.0-only -->
<!-- Copyright (c) 2026 Riley Porter -->

# g2core-sim

Run g2core on a Linux PC with simulated hardware and time. No board is required. The simulator uses the
firmware's motion code and records every segment, step timeline, output change and reply. Its 88 G-code
programs cover ordinary motion and controller edge cases.

You need Python 3, GNU make and a C++ compiler with 32-bit support (`g++-multilib` on Ubuntu). CI uses `g++-14`;
recordings made with GCC 16 are reproduced byte for byte by GCC 13 and 14. Set `CXX` to choose a compiler. The test tools are a submodule
(`sim/tools`, the g2emu repository): fetch them once with `git submodule update --init sim/tools`. Then, from the
repository root, run the same checks as CI with four workers:

```sh
python3 sim/tools/check/ci.py --jobs 4
```

The recipe builds `sim/build/g2core-sim`, runs the Python tests, then applies three independent checks:

1. **Run:** every corpus program must complete and produce an end record. Crashes, hangs and incomplete
   output fail here. Some corpus programs deliberately provoke firmware error replies; those are recorded.
2. **Compare:** every decompressed byte must equal its committed reference in `sim/recordings/`, including
   replies, event ticks, segments and the final step hashes. Missing or extra programs also fail.
3. **Limits:** measured axis velocity steps, forward/reverse durations, actual stops and planner-direction
   diagnostics must match the reviewed `sim/limits-known.json`. A newly failing check, a changed known
   failure or a stale entry all fail. Known firmware defects remain visible rather than making every PR red.

## Investigating a red check

Start with the named program and first differing record or limit measurement. Reproduce just that program:

```sh
python3 sim/tools/check/recordings.py run sim/corpus/feature/smoke.gcode --jobs 1
```

For a custom program, use the executable directly:

```sh
sim/build/g2core-sim path/to/program.gcode --setup sim/corpus/_setup.gcode \
  --out sim/build/example.jsonl --meta sim/build/example.meta.jsonl
```

A segment's `k` is its preparation tick, not its execution time. Use the metadata lifecycle records for
execution timing. Optional seam traces inspect module boundaries; their build is separate from the gate. See the
[format, motion-check mathematics and findings](docs/simulator.md) before interpreting a limit report.
Do not widen a tolerance or silently exclude a case to make a check green.

## Changing behavior deliberately

A motion fix comes with a test that fails before the fix and passes after it. Add a small reproducing
G-code program under `sim/corpus/feature/` (filenames beginning with `_` are reserved for setup), or a
synthetic checker test under `sim/scripts/test_*.py` when the change is to the checker itself. Corpus
programs may use the input directives described in the format document. Keep the reproducer short.

Run the failing check on the old code, apply the fix, then run the whole recipe. Inspect which replies,
segments, ticks, final counts and limits changed. To update main references intentionally:

```sh
python3 sim/tools/check/recordings.py regen --jobs 4
```

This reruns the corpus and rewrites only changed main references, with deterministic gzip headers. It
never updates the known-failures table. Explain each changed limit measurement, remove resolved entries,
and update its program manifest when adding a test. The limits report records observations for review;
it is not approval to bless every observation. Existing entries identify the source finding or explicit
stop cause. Commit the fix, reproducer and reviewed references together, then rerun the complete recipe.
Do not commit generated captures, metadata or seam traces.

## Sanitizer diagnostics and runtime

Captures, per-stage timings and the limits report are in `sim/build/ci/`. The GitHub Actions workflow uploads
those files on failure too. Its separate address/undefined-behavior sanitizer job is initially nonblocking:
existing firmware defects need triage, and sanitizer failures remain visible in its diagnostics. The vptr
check is disabled because the firmware uses `-fno-rtti`; AddressSanitizer and the remaining UBSan checks
stay enabled. Instrumented constructors also retain upstream base-class vtables whose methods are
only declared. The sanitizer build supplies aborting definitions in `host/src/sanitizer_bases.cpp`;
concrete overrides still perform all work, and reaching a fallback is a hard failure.
The instrumented build enables recovery and CI sets `ASAN_OPTIONS=halt_on_error=0` and
`UBSAN_OPTIONS=print_stacktrace=1:halt_on_error=0`. This lets later diagnostics appear, but reports after
undefined behavior are leads to investigate, not proof of independent defects. Fatal signals can still stop
a process. `tools/check/sanitizers.py` deduplicates reports by program, sanitizer, kind, source file and line,
compares the known kind/file/line sites in `sanitizers-known.json`, and flags new or removed sites.
Which reports a sanitizer runtime can make depends on the compiler, so the known set names the compiler it was
reviewed with (the one CI pins, `g++-14`). With `--compiler-version` from another major version, or no compiler identified, the differences
are printed and not judged. Two overlapping `strcpy` calls in `config.cpp` (lines 530 and 605) are reported only
by newer compilers; they are kept under `sites_reported_by_other_compilers` as a record. The comparison does
not read that key.
The known set maps each site to a finding number. Its `baseline_reports` snapshot is evidence for
nongating per-program deltas, which are always included in the JSON artifact. Unlike exact motion-limit
entries, undefined-behavior manifestations depend on stack layout: removing trace wrappers changed which
programs reported invalid boolean loads at the same known site. A repeat of the seven affected programs
with the same binary reproduced the list, but that does not make it stable across builds.
Keep both raw logs and the JSON summary;
review each new report before updating the known set. The entire job remains nonblocking.

On the initial local four-worker run, the corpus took 14.7 seconds, comparison 0.6 seconds and limits
75.2 seconds (an already built binary). Hosted-runner timings may differ; no job split is needed at this scale.

## Optional internal traces and source coupling

The normal build and PR workflow do not compile seam-trace emitters or their generated wrappers.
To inspect parser, canonical-machine, planner or cycle boundaries deliberately:

```sh
make -C sim -j4 traces
sim/build-traces/g2core-sim sim/corpus/feature/smoke.gcode --setup sim/corpus/_setup.gcode \
  --out sim/build/example.jsonl --trace-planner sim/build/example.planner.jsonl
G2CORE_SIM_TRACES="$PWD/sim/build-traces/g2core-sim" python3 -m unittest discover -s sim/scripts
```

The trace executable accepts `--trace-parser`, `--trace-cm`, `--trace-planner` and `--trace-cycles`.
It uses its own `build-traces/` objects. The normal executable rejects these flags with a build instruction.
Trace emitters mirror internal structures and may need updating when a member is renamed or removed;
a trace build failure never blocks a PR. For example, the junction correction removed
`cfgAxis_t.high_junction_accel`, and the optional canonical-machine trace dropped that field with it.
`gen_traces.py` reads the optional build's object files when regenerating wrappers.

The required recording/metadata observer still has deliberate, smaller dependencies:

- Settings: `cm->junction_integration_time`, axis `jerk_max`, `jerk_high`, `velocity_max`, `feedrate_max`,
  and `st_cfg.mot[].motor_map` / `steps_per_unit`.
- Planner diagnostic/block identity: `mr`, `mr->run_bf`, `mr->r`, `target`, `unit`, `gm.motion_profile`,
  `target_steps`, `position_steps` and `mr->r->exit_velocity`.
- Execution lifecycle: `st_pre.dda_ticks`, `buffer_state`, `block_type`, prep ownership/type constants,
  the host DDA timer's running state, and `st_run.dda_ticks_downcount`. The build globalizes the private
  `_ZL6st_run` symbol with `objcopy` for read-only observation.
- Main interception: the `st_prep_*` signatures and planner command buffer fields, host controller/timer
  entry points, and the `st_request_load_move` wrapper. The null-command host mitigation additionally
  mirrors the small JSON-command queue and globalizes `_exec_json_command`.

Renaming those interfaces requires updating the observer or host adapter and rechecking all main and metadata
records. These are simulator dependencies, not motion-code patches. `--dump-config` uses the built
configuration table and symbol lookup; its JSON formatting helpers are independent of seam-trace emitters.

## Host arithmetic

The reference build uses 32-bit IEEE single precision, SSE2, contraction disabled and fixed musl/FreeBSD
transcendental implementations. This controls host-library and intermediate-precision differences; it is
not a claim of bit-for-bit agreement with every firmware compiler and board math library. The implementation
document describes the hardware stand-ins and known deviations. The simulator does not modify the motion
sources to run them on the host.

## Optional corpus coverage

```sh
make -C sim -j4 coverage
python3 sim/scripts/coverage.py --no-build --jobs 4
```

Open `sim/build-coverage/results/html/index.html` for per-file source coverage. This separate `-O0`
build uses gcov and Python's standard library; it does not change the PR gate. Counters are isolated
per program, and a repeat needs a fresh `--output` directory. The [measurement and exclusions](docs/coverage-summary.md),
[ranked behavior gaps](docs/coverage-gaps.md), [parser inventory](docs/coverage-parser.md) and
[legacy candidates](docs/coverage-legacy.md) describe the original 58-program baseline. The [override tests](docs/override-tests.md) add ten programs
and explain the newly exposed defects, including a speed step on an ordinary feed increase.

## Source notices

Simulator code follows the repository's GPLv2 license; see [the project license](../LICENSE) and
[GPLv2 text](../g2core/LICENSE-gpl-2.0.txt). Adapted g2core/Motate portions retain their original copyright
and component exceptions in the relevant files; see the [source inventory](docs/source-notices.md). `host/src/libm_musl.cpp` is adapted from the Rust libm crate, version 0.2.16,
which derives from musl and FreeBSD. It retains the MIT copyright/permission and SunPro notices
(`MIT AND SunPro`); `hypotf` is musl MIT code. See [math provenance](docs/math-provenance.md)
for the function-by-function sources and the limits of the adaptation. Imported corpus files identify their TinyG2 source in their first comment.

The [soft-limit cases](docs/soft-limit-tests.md) cover every axis boundary, disabled limits and arcs,
including the current soft-limit failures and their coverage measurements.

Compiler selection follows the environment's `CXX` and `CC` (or make command-line
assignments). The build signature records both compiler identities and effective
flags; changing them rebuilds objects in the same build directory. Compiler
queries use `CXX`, including the math-import audit and the matching gcov tool for
coverage. `G2CORE_SIM` selects an existing executable consistently for recording,
integration-test and motion-limit runs; it does not change what `make` builds.
Known-violation matching compares every recorded field, including uncertainty,
planner step and direction excess. Numeric evidence uses relative/absolute
tolerance 1e-6; field presence and nonnumeric evidence must match exactly.
Human annotations (`finding`, `kind`, `cause`, `cross_check`, `junction_corrected`,
`related`) exist only in the known table and are excluded from evidence matching.
