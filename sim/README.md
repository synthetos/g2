# g2core-sim

Run g2core on a Linux PC with simulated hardware and time. No board is required. The simulator uses the
firmware's motion code and records every segment, step timeline, output change and reply. Its 58 G-code
programs cover ordinary motion and controller edge cases.

You need Python 3, GNU make and a C++ compiler with 32-bit support (`g++-multilib` on Ubuntu). From the
repository root, run the same checks as CI with four workers:

```sh
python3 sim/scripts/ci.py --jobs 4
```

The recipe builds `sim/build/g2core-sim`, runs the Python tests, then applies three independent checks:

1. **Run:** every corpus program must complete and produce an end record. Crashes, hangs and incomplete
   output fail here. Some corpus programs deliberately provoke firmware error replies; those are recorded.
2. **Compare:** every decompressed byte must equal its committed reference in `sim/recordings/`, including
   replies, event ticks, segments and the final step hashes. Missing or extra programs also fail.
3. **Limits:** measured axis velocity steps, forward/reverse durations, actual stops and planner-direction
   diagnostics must match the reviewed `sim/limits-known.json`. A newly failing check, a changed known
   failure or a stale entry all fail. Known firmware defects remain visible rather than making every PR red.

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
a process. `scripts/sanitizers.py` deduplicates reports by program, sanitizer, kind, source file and line,
compares `sanitizers-known.json`, and flags new or removed reports. Keep both raw logs and the JSON summary;
review each new report before updating the known set. The entire job remains nonblocking.

On the initial local four-worker run, the corpus took 14.7 seconds, comparison 0.6 seconds and limits
75.2 seconds (an already built binary). Hosted-runner timings may differ; no job split is needed at this scale.

## Investigating a red check

Start with the named program and first differing record or limit measurement. Reproduce just that program:

```sh
python3 sim/scripts/recordings.py run sim/corpus/feature/smoke.gcode --jobs 1
```

For a custom program, use the executable directly:

```sh
sim/build/g2core-sim path/to/program.gcode --setup sim/corpus/_setup.gcode \
  --out sim/build/example.jsonl --meta sim/build/example.meta.jsonl
```

A segment's `k` is its preparation tick, not its execution time. Use the metadata lifecycle records for
execution timing. Optional `--trace-parser`, `--trace-cm`, `--trace-planner` and `--trace-cycles` files help
inspect module boundaries; normal CI neither creates nor compares them. See the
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
python3 sim/scripts/recordings.py regen --jobs 4
```

This reruns the corpus and rewrites only changed main references, with deterministic gzip headers. It
never updates the known-failures table. Explain each changed limit measurement, remove resolved entries,
and update its program manifest when adding a test. The limits report records observations for review;
it is not approval to bless every observation. Existing entries identify the source finding or explicit
stop cause. Commit the fix, reproducer and reviewed references together, then rerun the complete recipe.
Do not commit generated captures, metadata or seam traces.

## Host arithmetic

The reference build uses 32-bit IEEE single precision, SSE2, contraction disabled and fixed musl/FreeBSD
transcendental implementations. This controls host-library and intermediate-precision differences; it is
not a claim of bit-for-bit agreement with every firmware compiler and board math library. The implementation
document describes the hardware stand-ins and known deviations. The simulator does not modify the motion
sources to run them on the host.
