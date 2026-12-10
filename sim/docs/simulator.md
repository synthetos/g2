<!-- SPDX-License-Identifier: GPL-2.0-only -->
<!-- Copyright (c) 2026 Riley Porter -->

# g2core-sim: recording format and implementation

The simulator builds the unmodified g2core motion sources as a Linux program and runs G-code with
simulated time. It records stepper segments, step timelines, output changes and firmware replies.
The committed main recordings are g2core's regression references. See [the contributor guide](../README.md)
for the build, CI recipe, deliberate recording updates and adding a test.

The hardware stand-ins in `sim/host/` replace pins, timers and serial I/O. The parser, canonical machine,
planner, segment executor, stepper DDA, encoder, spindle, coolant, homing, probing and feedhold use the
firmware sources. The initial source baseline is upstream `edge-preview` at `e524b502`.

The executable's default machine-time limit is 600 seconds; the corpus runner selects 1800 seconds.
Exit 0 means input finished and the machine reached its termination condition (normally idle for one
second of machine time); exit 1 means its time limit was reached. Hard resets terminate the recording.
A successful process must also produce a complete recording ending in `end`.

Only main recordings are committed, as deterministic gzip files. Normal CI captures main recordings
and metadata, without seam traces. The optional `make traces` executable accepts `--trace-*` arguments to expose internal calls for debugging;
those captures can be large and should be streamed when analyzed.

## Output format (JSON lines)

| `t` | Meaning | Fields |
|---|---|---|
| `header` | first line | `harness` (format version), `board`, `settings`, `dda_hz`, `setup`, `program` |
| `seg` | one stepper segment (`st_prep_line`) | `k` tick, `v0`/`v1` velocities, `st` steps per motor, `fe` following error, `dt` segment time |
| `dwell` / `oobdwell` | a dwell queued for the steppers (in band / out of band) | `k`, `ms` |
| `cmd` | a synchronous command reaching the steppers (M-codes etc.) | `k`, `type`, `line` |
| `out` | an output pin changed (spindle enable/direction/PWM, coolant, digital outputs) | `k`, `pin`, `v` |
| `in` | simulated digital input changed | `k`, `n` input number, `v` active state |
| `pm` | motor power mode set | `k`, `m` zero-based motor, `v` mode |
| `en` | motor enable output changed | `k`, `m`, `v` enabled state |
| `me` | explicit motor enable-with-timeout call | `k`, `m`, `v` timeout in ms |
| `md` | explicit motor disable call outside power-mode setting | `k`, `m` |
| `tx` | a line the firmware sent to the host | `k`, `s` (the text) |
| `end` | last line | `k`, `steps` (pulses per motor), `pos` (net position per motor), `hash` (FNV-1a of each motor's step and direction timeline) |

`k` is the DDA tick (400 kHz, 2.5 µs). The per-motor hash covers the exact tick of every step pulse, so any change
in step timing changes it, even when the segment records happen to match.

`cmd` records leave out the command's value and flag arrays: several callers fill them only partly, and the rest
is uninitialized stack memory that changes from run to run. A command's effects show up as `out` records and
positions.

## Motion limits and metadata (`--meta <file>`)

The main recording is unchanged by metadata. In particular, a `seg` record's `k` is its **preparation** tick,
not its execution start. The first two segments can be prepared one tick apart; later preparation intervals
need not equal the preceding segment's duration. Never infer an abrupt stop by subtracting those timestamps.

The optional JSON-lines sidecar starts with `{"t":"meta_header","version":1,"dda_hz":400000}`. Ordinals
are zero-based line indexes in the main recording, including its header and non-motion records.

| Type | Association and contents |
|---|---|
| `settings` | `before_record`: settings in force before that main-record ordinal; `k`: observation tick; full `jt`, six axis objects (`jerk_max`, `jerk_high`, `velocity_max`, `feedrate_max`), five motor objects (`axis`, `steps_per_unit`). First snapshot follows startup, before motion; later snapshots appear when values change. |
| `planner` | `record`: matching `seg` ordinal; `k`: preparation tick; `motion_profile` selects normal (0) or fast (1) jerk. `unit`, `exit_velocity`, `target_steps`, `position_steps` are diagnostic observations. The checker does not use the planner unit or exit velocity to decide a physical violation. Absolute step positions seed the quantisation error calculation after encoder resynchronisation. |
| `lifecycle` | `record`: matching `seg`; `block`: run-local block ordinal; `prepared_k`, actual `load_k`, actual `end_k`, integer `duration_ticks`, and `state` (`completed`, `interrupted`, `cancelled`, `never_loaded`). Unloaded segments have null `load_k`. `after_record` is the number of main records already written when this metadata was emitted. |

Snapshot observations occur before main records and at controller boundaries, so flat, grouped, text and
internally changed settings use the same mechanism. `before_record` disambiguates multiple changes at one tick.
Blocks are identified by transitions of runtime context, buffer, ramp buffer and target; timestamps also split
noncontiguous execution. No addresses are written into the sidecar. Lifecycle observation reads the stepper's
runtime counter after interrupts and load requests; `objcopy` exposes that private symbol without changing
motion code. A loaded segment interrupted before its planned duration retains both its actual end and its
planned duration. A segment loaded into a stopped timer has zero executed duration and is not treated as motion.

Version 1 field contract (all JSON numbers are finite; floats use nine significant digits to round-trip f32):

- `meta_header` is emitted once when the sidecar opens. `version` is integer 1; `dda_hz` is ticks/second.
- All `k`, `prepared_k`, `load_k` and `end_k` values are integer DDA ticks from simulator start. `record`,
  `before_record` and `after_record` are integer main-record ordinals/counts, not segment ordinals.
- Each `settings` record has its own integer `version=1`. `jt` is the raw firmware setting in thousandths of a minute;
  the junction formula uses `T = jt/1000` minutes (0.75 therefore means 0.00075 minutes). Jerk settings
  are in millions of axis units/minute cubed. XYZ axis units are mm; ABC axis units are degrees.
  `velocity_max` and `feedrate_max` are axis units/minute. Motor `axis` is zero-based XYZABC (0..5);
  an unmapped motor has the firmware's out-of-range value. `steps_per_unit` is motor steps/axis unit.
  Array order is the firmware axis/motor order; snapshots always contain every axis and motor.
- `planner` is emitted immediately after a successful segment preparation. `unit` has six dimensionless
  components in the firmware's mixed six-axis path space. `exit_velocity` is the planned ramp exit in
  path units/minute. `target_steps` and `position_steps` have one fractional absolute motor-step value per
  motor: the current prepared target and previous prepared position, before any later encoder resync.
  `motion_profile` is integer 0 (normal) or 1 (fast); only this field selects the gate's jerk setting.
- `lifecycle` is emitted when a loaded segment ends or an unexecuted preparation is cancelled/discarded.
  `duration_ticks` is its planned integer DDA duration. Loaded segments have integer `load_k`; unloaded
  segments have null. `end_k` is the observed completion/interruption/discard tick. `completed` means all
  planned ticks ran; `interrupted` means execution was stopped or the run ended; `cancelled` means preparation
  was invalidated before execution; `never_loaded` means still pending at run end. Lifecycle records retain
  preparation order, and there is exactly one lifecycle and one planner record per successful preparation.
- `block` is an opaque, run-local increasing ordinal, never a pointer or G-code line number. Consecutive
  records with one ordinal promise one straight runtime block with constant direction and profile, though
  speed may vary. A new runtime context, buffer, ramp or target creates a new ordinal. The checker also
  verifies this promise using each segment's own step direction and uncertainty in velocity units; a
  metadata identity cannot silently combine a corner. Gaps or settings changes split its reconstruction.


Run the shared, standard-library-only checker from `sim/`:

```sh
python3 tools/check/limits.py --corpus corpus --work-dir results/limits \
  --sim './build/g2core-sim {program} --setup corpus/_setup.gcode --out {out} --meta {meta}' \
  --known limits-known.json --report results/limits/report.json --survey
```

`--sim` is split into arguments before substituting paths; it is never executed by a shell. The same template
can name another simulator. `--recordings <directory>` checks existing main recordings with adjacent
`<program>.meta.jsonl` files (`--meta-dir` selects another metadata root). Gzip main recordings are streamed;
seam traces and root config fixtures are not main recordings. `--diagnostics <file>` streams each block
junction's step-derived and planner-derived velocity changes, uncertainty and direction discrepancy.

* **A: junction step.** Sum motor step deltas over each contiguous block, map through settings, and normalize
  across XYZ millimetres and ABC degrees, as g2core does. Compare the outgoing and incoming axis velocities
  against `(sqrt(3)/10) * (jt/1000)^2 * jerk * 1e6`; the outgoing block's motion profile chooses the jerk.
  Settings and motor scales come from the sidecar, not defaults. The ordinary X/Y default bound is
  97.4278579 mm/min. Rotary results and bounds use degrees/min. Duplicate mapped motors must agree on travel;
  inconsistent or missing metadata fails loudly.
* **B: reversal time.** Generate a long line, a short line, collinear vertices X=0,1,2,3,6 at F333, and a 1 mm
  square at F40 (below the default junction bound), then reverse the vertices. G92 sets the starting coordinate
  without a positioning move. Sum segment durations in seconds; allowance is one DDA tick plus 10 ppm.
* **C: abrupt stop/start.** Actual load/end times establish contiguity. Gaps, cancelled motion and run endings
  compare velocity to/from rest with the same axis bound. Interrupted segments use their executed fraction of
  the DDA's linear velocity ramp. Known intentional hard stops remain visible and are labeled by cause.
* **I: indeterminate queued limits.** A change to `jt`, `jerk_max` or `jerk_high` during executed motion
  makes the already-queued junction limits unknown until the next rest. Settings observation ticks are
  checked against actual execution intervals, including changes after the last preparation and changes
  that revert before another preparation. Junctions and the eventual stop are reported as their own kind
  and counted; they fail unless explicitly listed. Their `bound` is only the nominal observed setting,
  not a claim about the setting used when queued. These replace A/C verdicts during that interval; D
  remains independent. Motor scales still use the setting at preparation, since they determine the
  prepared step displacement. A gap or zero-speed restart after a rounded zero-speed exit establishes rest.
* **D: direction diagnostic.** A step-derived velocity jump disagreeing with the planner-unit diagnostic by
  more than the derived uncertainty and speed allowance is reported separately, never silently ignored.

Zero-step segments bridge moving segments and cannot conceal a reversal. Commands and dwells matter through
actual execution gaps, not their mere presence in the main stream. Internal endpoint speed jumps within a block
are checked too. Blocks need only accumulated step sums and exceptional internal speed jumps in memory; main
records and metadata are streamed; only the small timeline of limit-setting changes is retained.
Within each block, compare each segment's own implied axis velocity with the summed block direction.
Subtract its directional uncertainty and the existing 0.01 units/min allowance; fail if the remaining
excess exceeds **1% of that axis's junction bound**. This guard limits the contribution from mis-grouping
on each side to 1% (two sides can contribute 2%); it does not change check A's threshold. A planted
90-degree corner fails. Smaller excesses are counted and printed as `direction_noise`: per-segment
direction noise beyond the step-rounding model. `segments` counts noisy segments once; `worst` reports
preparation `tick`, `axis`, raw `velocity_difference`, velocity `uncertainty`, residual `excess` after
uncertainty and the 0.01 allowance, and `guard_limit` (axis units/min). Microscopic noise inside the existing
allowance is not counted. The per-segment model omits Cartesian multiply/add rounding before inverse
kinematics; it is less complete than the block sum. Check D independently validates the block estimate
against planner direction (zero disagreements in all four original surveys; the largest discrepancy
uses 41.14% of its uncertainty-plus-speed allowance). The largest baseline per-segment residual is
0.30486845 mm/min, in `tinyg2/test_013_coordinate_offsets` Y at preparation tick 8763691
(raw difference 0.32117650, model uncertainty plus speed allowance 0.01630805). A second streaming pass
checks the segment guard, retaining only each block's summed direction and record interval.

| Build | Noisy segments | Affected programs | Largest residual (mm/min) |
|---|---:|---:|---:|
| Baseline | 2312 | 25 | 0.30486845 |
| Junction correction | 2684 | 25 | 0.29228941 |
| Deceleration guard | 2292 | 24 | 0.30486845 |
| Both corrections | 2642 | 25 | 0.29228941 |

These are model-noise counts, not additional physical violations or expected-failure entries.

The remaining velocity allowance is 0.01 axis units/min for endpoint rounding (finding 40 includes -0.0012).
It does not hide direction reconstruction error. `tools/check/limits_blocks.py` derives a per-axis uncertainty:
half an f32 ulp at each absolute step endpoint, plus half an ulp for each subtraction, converted to axis units.
For measured displacement length L and error-vector norm R, true length is at least L-R; the normalized-axis
error is at most `(E_i + abs(unit_i)*R)/(L-R)`, capped at 2. Multiply each side's directional error by its speed
and add. An unresolved direction has error 2. The report counts axis junctions within their uncertainty and
speed allowance of the bound. Synthetic tests round absolute step positions before subtracting them.

`limits-known.json` names all 88 programs and lists individual violations, with tick, axis, measured step,
bound, uncertainty, kind and finding number (or an explicit intentional-stop cause). The gate prints **ADDED**,
**REMOVED** or **CHANGED** records and exits nonzero on any mismatch, including a missing previously passing
program. `--survey` prints every program before returning that same verdict; `--report` writes measurements
for review and never updates the known-failures file. Regenerate expectations only after explaining the changes.

The original baseline has 940 finding-41 axis violations in 38 programs, five intentional hard stops, and the
collinear reversal finding 42 (1.164275306 s forwards, 1.302858392 s backwards). With the deceleration guard,
the reverse becomes 1.164275306 s. With the junction correction, the direction quantisation residuals disappear
under the derived uncertainty; 644 axis junctions lie within uncertainty of the bound. Two **executor-speed**
residuals remain in `feature/arc_edge`, separate from finding 41: an outgoing Z endpoint overshoot and an
incoming X speed after an arc error/clear. Their planner-derived jumps also exceed the bound; they are reported
by separate kinds and their measured endpoint speeds in the diagnostic surveys. A motion-code correction
requires separately explained updates to `limits-known.json`. The Z case extends finding 40
(executor endpoint accuracy);
the X case is finding 43.
The X case follows an invalid arc and alarm clear while an earlier arc still executes: the feedhold path
assigns `mr->entry_velocity = mr->segment_velocity`, which still holds the preceding segment's start speed.
The original program reproduces this assignment; simplified line-only attempts have not reproduced it.
That assignment is now corrected (finding 43 fixed), and the X entry has left the known list.
The largest baseline scalar speed discontinuity is `test_012_slow_moves`: 22 to 1000 mm/min at an X
reversal, a 1022 mm/min axis step at tick 11459673 now listed under finding 48.
The stale MIXED_DECELERATION shortcut starts the reverse block at 1000 despite its actual
entry speed being 22. The #535 guard removes that shortcut. The junction fix also removes
the symptom indirectly: it lowers the previous exit limit from 1000 to 48.7139, causing
back-planning to select ASYMMETRIC_BUMP instead. Baseline, junction-only, guard-only and
combined builds execute axis steps of 1022, 44, 44 and 44 mm/min respectively.
Across all contiguous block junctions, the median endpoint error is zero. Absolute p99 is 0.0007574
path units/min in baseline (4313 junctions), and 0.00409 with both fixes (4310 junctions). The maxima
are rotary moves: 1.1485 and 0.9394 **degrees/min**, respectively, not millimetres/min.
These variant measurements are diagnostic evidence; the unpatched simulator uses `limits-known.json`.

## Parser trace (`--trace-parser`, `<name>.parser.jsonl.gz`)

The parser trace records each block
entering `gcode_parser.cpp` and every call the parser makes into the rest of g2core, with exact arguments and
return values:

```
{"t":"line","s":"G1 X10 F600","frm":1}        the block as received; cm->gm.feed_rate_mode (read directly)
{"t":"call","f":"cm_set_feed_rate","a":[600],"r":0}
{"t":"call","f":"cm_straight_feed","a":[[10,0,0,0,0,0],[true,false,false,false,false,false],0],"r":0}
{"t":"set","f":"gm.motion_mode","v":4}        the parser wrote cm->gm.motion_mode itself (G80)
{"t":"ret","r":0}                             the parser's status
```

- Each of the 46 functions `gcode_parser.o` imports has a `--wrap` wrapper, generated from the object's own
  import list by `scripts/gen_traces.py` (output committed: `host/src/trace_wraps.cpp`, `host/trace_wraps.mk`),
  which generates the canonical-machine trace's wrappers too: one wrapper per symbol, a hook per trace.
- Entry is hooked twice: `gcode_parser()` (text mode) and `gc_run_gc()` (JSON mode's `{"gc":...}`, which calls
  the parser inside its own object, out of `--wrap`'s reach).
- Only the parser's own calls are recorded, not what those calls do in turn. Floats print with 9 significant
  digits, which round-trips a float exactly.

## Canonical-machine trace (`--trace-cm`, `<name>.cm.jsonl.gz`)

A trace of the canonical machine at its module boundary. It records every call into
`canonical_machine.cpp` and `plan_arc.cpp` (one unit: the arc state is part of `cmMachine_t`) from another module
(48 entry points: the parser's calls, `cm_arc_callback` from the controller, cycles, the planner runtime and
start-up), every call it makes out (37 functions: `mp_aline` with the whole G-code
state, `mp_dwell`, `mp_queue_command` with the callback's name, position setters, reports), and how its state
changes:

```
{"t":"sync","d":{...}}                                  state changed outside a recorded entry (the first: all of it)
{"t":"enter","f":"cm_straight_feed","a":[[2,0,0,0,0,0],[true,false,...],0]}
{"t":"call","f":"mp_aline","a":[{"linenum":0,"motion_mode":1,"target":[2,0,0,0,0,0],...}],"r":0}
{"t":"exit","r":0,"d":{"machine_state":5,"cycle_type":1,"gmx.position":[2,0,0,0,0,0],...}}
```

- **State** is the active machine (cm1/cm2) flattened to about 95 named fields: configuration (offsets, per-axis
  settings as arrays), runtime states, `gm`, `gmx`, the arc (`arc.*`, with its own `arc.gm`) and the tool table. Records carry only changed fields.
- A call out also carries the state it changed (`cm_alarm` sets the machine state; during the G28 spin-wait the
  simulated interrupts run inside `mp_planner_is_full`). The exit record carries everything the entry changed,
  so a replay can compare its whole state after every entry, not only the calls.
- `cm_arc_callback` runs every controller pass. The passes where it returns at once (no arc running, or the
  planner full; both only read state) are not recorded, so the trace holds one entry per arc segment.
- Left out: per-pass getters (`cm_get_*`), the assertion and deferred-write hooks that run every pass, and the
  `nvObj_t` configuration accessors. Their effects show up in `sync` records.
- Values in queued command arrays are recorded only where they are set (finding 15).

## Planner trace (`--trace-planner`, `<name>.planner.jsonl.gz`)

The trace observes the planner and the executor together (`planner.cpp`, `plan_line.cpp`,
`plan_zoid.cpp`, `plan_exec.cpp`: they share the planner buffers, so they are one unit). It records every call
into the unit from another module **with its DDA tick** (22 entry points: `mp_aline` and the other queueing
calls from the canonical machine, and the interrupt-driven ones from the stepper, `mp_exec_move` and
`mp_forward_plan`), every call it makes out (39 functions; above all `st_prep_line`, every segment), and the
state it shares: the canonical machine's fields (it reads the rotation matrix and axis limits, and writes
`hold_state` during feedhold), the kinematics object (`kn.*`) and which planner is active.

```
{"t":"enter","k":161032,"f":"mp_exec_move","a":[]}
{"t":"call","f":"en_read_encoder","a":[0],"r":12}
{"t":"call","f":"st_prep_line","a":[0,0.00421,[0.0448,0,0,0,0],[0,0,0,0,0],1.66e-05],"r":0}
{"t":"exit","r":0,"d":{"kn.joint_position":[...],"kn.last_known_steps":[...]}}
{"t":"repeat","p":2,"n":193}
```

- The unit's own state (queue, runtime) is not recorded: a replay rebuilds it from the entries, and the calls
  out check it, segment by segment.
- Queued command callbacks (`bf->cm_func`, run by `mp_runtime_command`) are called through a pointer, out of
  `--wrap`'s reach. When a command is queued, `upstream_fixes.cpp` stores the real callback and queues a
  trampoline instead, which records the call as `{"t":"call","f":"cm_exec","a":["_exec_spindle_control",...]}`
  with the state it changes, then runs the real one.
- While moving, g2core polls: every controller pass the planner callback requests a forward plan, and the
  forward plan finds nothing to do (status 3). Identical consecutive groups (period 1 or 2, same tick spacing)
  become one `repeat` record: 36 MB of raw trace for the smoke program becomes 2 MB. A replay still runs every
  call.
- Planner-callback calls that take the trivial early exit are not recorded at all; the simulator predicts them
  with the same tests the callback makes and writes a `warn` record if a skipped call changed anything (none do
  in the corpus).
- Shared state is compared as raw bytes first, and rendered as text only when the bytes differ, so recording
  costs about 8x the plain run instead of 100x.

## Cycles trace (`--trace-cycles`, `<name>.cycles.jsonl.gz`)

The homing and probing cycles (`cycle_homing.cpp`, `cycle_probing.cpp`) as one unit, in the canonical-machine
trace's format (sync, enter, call, exit; host/include/trace_cycles.h). Entries are the cycle starts, the aborts
from feedhold, the per-pass callbacks while a cycle runs, the pin interrupt's dispatch to the internal handlers
(`din_internal`) and the cycles' queued callbacks (`cm_exec`). State is the active machine plus the kinematics'
`motor_map` and `hold_motor`. Encoder snapshots, forward-kinematics results and status messages are recorded by
value. While a move runs the callbacks poll; identical consecutive groups are written once with a repeat record.

## Corpus

- `corpus/_setup.gcode`: sent before every program. `settings_default.h` disables every axis
  (`xam` … `aam` = 0) and powers motors only while moving; the setup enables X, Y, Z, A and sets every motor's
  power mode to 2.
- `corpus/tinyg2/` (25): programs from the original TinyG2 firmware's test headers (`tests/*.h`, `gcode/*.h`),
  converted by `scripts/import_tinyg2.py`. Each file's first line names its source.
- `corpus/feature/` (63): small programs written for one feature each: smoke, dwells, feedhold + resume, feedhold +
  queue flush, feedhold + job kill (^D), job kill mid-move, feedhold with a Z lift, feedhold combinations (`~` during the deceleration, `!` during the return move, `!` when idle), homing X against a simulated switch (search, latch, backoffs), probing (G38.2 hit, G38.3 quiet miss, G38.4 away from contact, a G38.2 miss that alarms), a limit switch, the STOP and ALARM input actions, spindle and coolant synchronized with motion, arcs in all three planes (center and radius, plus a
  helix), `arc_edge` (every arc error, full circles with turns, negative R, inverse-time and inch arcs), inverse-time feed (G93), short-segment curves (a 315-chord circle and a 1440-segment spiral), and
  `parser_edge` (111 lines: comments, active comments, MSG, spacing and case, octal stripping, block delete,
  checksums good and bad, every G/M point code, offsets, G28/G30, M100/M101, probing, homing, malformed words),
  and `offsets` (G10 L1/L2/L10/L20, G43/G43.2/G49, G54-G56, G92 variants, inch mode and a radius-mode A axis,
  with values that aren't exact in binary, so the canonical machine's arithmetic order is checked).

### Input model (`host/src/xio_host.cpp`)

The host behaves like a sender that has the whole file:

- lines go in file order; control-only reads take only control lines, classified as `xio.cpp` does;
- `;@<ms> <text>` injects `<text>` at machine time `<ms>`, ahead of everything else (for example `;@1500 !` is
  a feedhold mid-move);
- `;@switch <input> <axis> <op> <value>` (op `<`, `<=`, `>`, `>=`) adds a simulated switch: digital input
  `<input>` is active while the axis's physical position (its motor's net steps / steps per unit) satisfies the
  comparison, for homing, probing and limit switches (`;@switch 1 X <= -20` is a switch 20 mm below the start
  position). Rules are evaluated after each DDA tick in which a motor stepped; a change runs the input's
  pin-change handling as the board's interrupt would and is recorded as `{"t":"in","k":..,"n":1,"v":1}`.
- `;@end <ms>` ends the recording at machine time `<ms>`, for a program that never goes idle (`feature/halt_clear`).
- `;@resume` is a barrier. Lines after it are held back until the firmware flushes its input (a `%` queue flush
  or a job kill), like a host that waits for the flush before sending more. A flush drops unread lines before
  the barrier. One `%` flushes twice in the same millisecond (controller, then the queue-flush operation); both
  count as one flush.
- A line starting with `%` always triggers a queue flush in g2core's controller, even outside a hold
  (`controller.cpp`, `_dispatch_kernel`), although `xio.cpp` only treats `%` as a control character during a hold.

Unknown `;@` directives, invalid or overflowing times, decreasing event times,
invalid switch rules and lines longer than 511 payload bytes fail before startup,
with the input filename and line number. Equal event times preserve file order.
Line endings may be LF or CRLF, and the final line need not end in a newline.

## How time is simulated

- The real `controller_run()` is the main loop. It never returns, so time is advanced from inside it:
  `hardware_periodic()`, the first task in `_controller_HSM`, runs 4 DDA ticks per controller pass.
- Each DDA tick runs the real stepper DDA interrupt. Every 400 ticks (1 ms), the SysTick events run (dwells,
  spindle ramps, timeouts). After each tick, the exec and forward-planning software interrupts run if they are
  pending, in the board's priority order.
- An interrupt therefore always runs to completion between two DDA ticks. On the board, the exec interrupt takes
  tens of µs and is pre-empted by DDA ticks. That doesn't change the results: the exec works from the encoder
  snapshot taken at the segment load, not from live counts.
- `ld --wrap` intercepts `st_prep_line`, `st_prep_dwell`, `st_prep_command`, `st_prep_out_of_band_dwell` and
  `mp_queue_command` to record them, then calls the real functions.
- **Busy-waits:** G28 and G30 (`_goto_stored_position`) wait for a planner buffer with
  `while (mp_planner_is_full(mp));`, relying on interrupts to free one. `host/src/spin_waits.cpp` detects the spin
  (a second "full" answer with no time passed) and advances one DDA tick per iteration, so the wait ends within
  2.5 µs of a buffer being freed, as on the board. A single check is unaffected, so no other timing changes.

### Matching the firmware's arithmetic

(See deviation 3 for the transcendental functions.)

The default simulated board is **gquintic-g**, whose `board/gquintic.mk` selects
SAMS70N20 (`QUINTIC_N20=1`): Cortex-M7 with an FPU. Other gquintic variants
select SAMS70N19. Motate's
`platform/atmel_sam.mk` selects `-mfloat-abi=hard -mfpu=fpv5-d16`; `arch/arm.mk`
selects Cortex-M7 Thumb code, GNU C++17, no RTTI and no exceptions. `Motate.mk`
defaults to `-Os`. Those firmware files do not explicitly disable FP contraction.

The PC build shares the language flags, then uses
`-m32 -msse2 -mfpmath=sse -ffp-contract=off -fno-fast-math` with `-O2`.
This gives 32-bit int/long/pointers and strict single-precision operations without
FMA contraction or x87 excess precision. Fixed float transcendental algorithms
are described in deviation 3 and [math provenance](math-provenance.md).
Compiler optimization, FMA, newlib versus host math, and undefined behavior can
still change results. Byte-exact PC regression is **not proof of board equality**.

Board timing is also material. The default gquintic timing is 400 kHz DDA,
0.5 ms minimum segments and a 12-buffer secondary queue. The Due comparison
timing profile uses 100 kHz, 1 ms and 10 buffers. Both use a 1 kHz dwell clock.
The Due is SAM3X/Cortex-M3 with soft-float, unlike gquintic. A timing/queue profile
does not emulate that processor, its math library, interrupts or pin topology.
These constants are compile-time board choices, not runtime motion settings. Committed regression recordings
continue to use gquintic. Board comparisons must match profile, settings and
initial machine state and read `dda_hz` from the first record.

## Stand-ins (`host/`)

| File | Replaces | Notes |
|---|---|---|
| `include/hardware.h` | `board/gquintic/hardware.h` | gquintic-g constants (5 motors, 6 axes, DDA 400 kHz, 0.5 ms min segment); checked by `check_hardware_constants.py` |
| `include/MotateTimers.h` | Motate timers | SysTick event list (as Motate, plus the fix below), SAM-exact `Timeout`, timer channels with pending flags |
| `include/MotatePins.h` etc. | Motate pins, debug, power | no-ops |
| `include/host_gpio.h`, `board_gpio.h` | `gpio.h` pins | logic copied from `gpioDigitalInputPin`/`OutputPin`; outputs record changes |
| `include/host_motor.h`, `board_stepper.h` | stepper drivers | record steps, direction and power mode |
| `src/board_gpio.cpp` | `board/gquintic/board_gpio.cpp` | keeps the upstream 9-of-10 `d_in[]` list (finding 1) |
| `src/board_hardware.cpp` | board init, safety manager, ESC spindle | the real `ESCSpindle` class |
| `src/temperature_stub.cpp` | `temperature.cpp` | no heaters |
| `src/upstream_fixes.cpp` | — | finding 2 |
| `src/recorder.cpp`, `xio_host.cpp`, `main.cpp` | — | recording, input, start-up and the time loop |

Start-up follows g2core's `setup()`: `hardware_init`, `persistence_init`, `xio_init`, wait until 400 ms, the
machine inits, then the startup inits.

## Deliberate deviations from the firmware

Each one avoids a crash or hang that a test program shouldn't depend on. All are listed here and in the code.

1. **Null arguments to `mp_queue_command`** (finding 2): the wrapper substitutes zero arrays. On the board the
   nulls read flash at address 0, which is harmless; on a PC they crash. `mp_json_command` (M100) makes the
   same call inside `planner.cpp`, out of `--wrap`'s reach, so the simulator replaces it with the same three
   steps; its static callback is made linkable with `objcopy --globalize-symbol` on `build/planner.o` (no code
   change).
2. **SysTick event list** (finding 3): `registerEvent` clears `next` when the list is empty. Without this, the
   simulator hangs on TinyG2's own `test_007_Mcodes`.
3. **Transcendental float functions come from musl/FreeBSD** (`host/src/libm_musl.cpp`: `cbrtf`, `hypotf`,
   `atan2f`, `sincosf`, `sinf`, `cosf`, linked with `--wrap`). Separate sine/cosine calls use the same
   kernels as the combined call, whether or not the compiler merges them. The libm is a platform detail: glibc's i386 `cbrtf`
   differs from the correctly rounded result in the last bit on 0.6% of inputs (12,069 of 2 million sampled),
   enough to change block profiles in an early corpus comparison; the firmware's newlib differs again. The
   musl/FreeBSD algorithms control these rounding differences. Correctly rounded `sqrtf` and exact
   integral rounding (`round`, `roundf`, `floor`) stay with the host. The object-import test rejects
   any other unwrapped math import, with one named exception: `cycle_jogging.o` uses host double
   `pow`. Its recording still depends on that library; a fixed double `pow` implementation is not included.
   The existing sine/cosine kernel also falls back to host `sincosf` for extremely large arguments
   (magnitude at least approximately 2^28 times pi/2); ordinary arc angles use the fixed kernels.
4. **A hard reset ends the recording** (`host/src/board_hardware.cpp`): `hw_hard_reset()` (`^X` or a reset input)
   writes the end record and exits normally, as the end of a program does. The firmware would restart instead;
   what it does up to the reset is the program's behaviour (`feature/reset`, `feature/input_reset`).

## Findings in g2core

Found while building the simulator. Reported upstream on 2026-11-18, grouped by area: synthetos/g2 #519-#528 and
synthetos/Motate #22 (finding 3); finding 6 was already #294. Not reported (by design, defaults or harmless): 4, 5, 7,
9, 13, 15. This list describes the source baseline `e524b502`; later fixes must update the regression expectations.

1. **`d_in[]` lists 9 of the 10 inputs** on gquintic (also G2v9 and ArduinoDue). It dates from 2017, while
   `din10` was edited in 2020. If input 10 is used for homing or probing, `gpio_read_input` reads through a null
   pointer. Verdict: an oversight. The simulator keeps it, so its results match the firmware.
2. **Twelve `mp_queue_command(fn, nullptr, nullptr)` calls** (eleven callers plus `mp_json_command`), and
   `mp_queue_command` copies AXES values from both pointers. Harmless on SAM, where address 0 is readable flash.
3. **Motate's SysTick event list can call an unregistered event.** In `SamTimers.h`, `registerEvent` into an
   empty list doesn't clear the event's `next`, and `unregisterEvent` doesn't clear the removed event's `next`.
   Sequence: the spindle ramp registers, then a dwell registers behind it, then both unregister. The next spindle
   change registers into the empty list with a stale `next` pointing at the dwell. The dwell callback then runs
   with its counter at 0, wraps it to 4294967295, and motion stops for about 49 days. Found on TinyG2
   `test_007_Mcodes` (`M3` … `M4` … `M5` mixed with moves); the mechanism is confirmed in the Motate source but
   not yet reproduced on a board. Fix: set `new_event->next = nullptr` in both paths.
4. **Short moves can end 1–2 steps past the target.** Step correction acts only when the following error exceeds
   `STEP_CORRECTION_THRESHOLD` (2 steps), so a smaller residual stays until a later move: `G1 X1` ends at 1282
   steps (1280 commanded, about 1.5 µm off), `G1 X1` then `G1 X2` ends exact. Recorded as a regression reference, including this endpoint residual.
5. **`settings_default.h` disables every axis**, so the default build moves nothing until axes are enabled.
6. **`planner.h` uses `HOT_DATA`** without including the header that defines it (it compiles on ARM only through
   include order).
7. **Motor 2's default travel per revolution is 40 mm** (a belt), so Y gets 32× fewer steps than X in the default
   settings.
8. **The `Stepper` base class ignores `setPowerMode`**, so on gQuintic motor 5 (a `StepDirHobbyServo`, which
   doesn't override it) `$5pm` always reads back 0. The simulator's motors copy the board's drivers
   (host_motor.h), so this is now what the recordings show.
9. **G28/G30 block the main loop** while waiting for planner buffers (`_goto_stored_position`). It works on the
   board, because interrupts free buffers, but it breaks g2core's non-blocking main-loop rule.
10. **`gp.modals[]` is never cleared between blocks**, so once any G0–G3 has appeared, `cm_arc_feed`'s
    "motion mode given on this line" argument stays true on later lines.
11. **`cm_check_linenum()` is unreachable.** `_verify_checksum` sets `gf.checksum`, then `_parse_gcode_block`
    clears all of `gf` before the flag is read, so line numbers are never checked against checksummed lines
    (the trace shows `N11 G1 X8*88` with no check).
12. **An unterminated plain comment** (`G1 X1 (abc`) makes `_normalize_gcode_block` step past the line's NUL and
    keep reading stale bytes from earlier, longer lines.
13. **"Octal stripping" strips only the first leading zero** (`X002` becomes `X02`). Harmless: `c_atof` is
    decimal.
14. **M50.x and M100.x with an unknown point code return 131** (G-code unsupported) instead of 132.
15. **Queued commands carry uninitialized values.** `mp_queue_command` copies six values and six flags, but
    `cm_select_tool` queues a one-element value array, `coolant_control_sync` a one-element value array and a
    two-element flag array, and `cm_set_absolute_origin` (G28.3) fills only the flagged axes. The callbacks read
    only what was set, so it is harmless, but the planner buffers hold stack garbage.
16. **`cm2`'s active-model pointer starts out pointing at `cm1`'s G-code model.** `canonical_machine_init()` sets
    `_cm->am = MODEL`, and `MODEL` expands to `&cm->gm` with the global `cm`, which is `cm1` while both machines
    are initialized. The canonical-machine trace shows it as `"am":"other"` when feedhold switches to `cm2`;
    it is corrected the first time `cm2` changes motion state. `_enter_p2()` repeats it on every feedhold with
    actions: `memcpy(&cm2, &cm1)` copies cm1's pointer, so cm2's active model points at cm1's state until cm2
    changes motion state.
17. **The arc P-word integer check can never fire.** `cm_arc_feed` tests `floor(P_word) - P_word > 0`, which is
    never true, so `G2 ... P1.5` is accepted and adds 1.5 turns (`feature/arc_edge`).
18. **The feedhold operation's `repack()` leaves stale actions behind.** When the six-action list is full,
    `repack()` moves the pending actions to the front but clears only the slots from the old end on, so the
    slots the moved actions vacated keep their old actions, and `run_operation()`, which stops at the first
    empty slot, runs them again. Needs more than six queued actions; no corpus program reaches it.
19. **Retracted.** This said jogging can't be started because the static `jog_config_items_1` rows are commented
    out. But `jogx`...`jogc` are built from a token list (`cfgSubtableFromTokenList jog_config_1`), are in the
    table as built, and `{"jogx":20}` runs the jogging cycle (`feature/jogging`). The number is kept.
20. **An alarm's job kill reports "Job killed by ^d".** `_run_alarm()` and `_run_shutdown()` reuse
    `_run_job_kill()`, message included, so a limit switch or alarm input reports a ^D nobody sent
    (`feature/limit_switch`, `feature/input_alarm`).
21. **The probe-input check can't fire.** `cm_straight_probe` copies the `uint8_t` `cm->probe_input` into an
    `int8_t` and tests it for -1, which only 255 matches, but "not configured" is 0 (the default). A G38.2 with
    no probe input configured moves to its target and reports a failed probe instead of the configuration
    alarm.
22. **Homing X skips the per-motor homing moves.** `_get_next_axis()` sets up the kinematics' homing moves only
    `if (ret_axis > 0)`, which leaves out X (axis 0) and calls `set_homing_done()` instead. Harmless with one
    motor on X; with two (a gantry) the per-motor squaring moves never happen.
23. **A halt stops step generation for good.** `cm_halt()` (the HALT input action; shutdown and panic halt the
    same way) calls `mp_halt_runtime()`, whose `stepper_reset()` stops the DDA timer; only `stepper_init()`
    starts it. After `{clear:n}` the next move is accepted and the machine reports running (`stat` 5), but no
    step is ever generated (`feature/halt_clear`). Not even a job kill recovers: its feedhold waits for a stop
    that never comes.
24. **gQuintic motors never power down.** `Trinamic2130` (motors 1-4) has the power states of `StepDirStepper`
    (`MOTOR_POWER_TIMEOUT_START`, `..._COUNTDOWN`) but its `periodicCheck()` only schedules SPI register reads,
    so the timeout is never started or counted down. Motors in power mode 2 (powered in cycle) or 3 (powered
    only when moving) stay energized after motion stops; mode 4 (reduced when idle) never reduces.
25. **Heaters 2 and 3 have no thermistor-voltage token.** Their rows in `config_app.cpp` repeat heater 1's
    `"he1tv"`, so `he2tv`/`he3tv` are unrecognized and the lookup finds heater 1's row.
26. **The JSON pair parser can read past the request.** `_get_nv_pair` tests characters with `strchr(set, c)`,
    which also matches the terminator, so on malformed input it skips past the end into the previous line's
    bytes. Separately, the index ranges come from hand counts that are off: `sys` is not in the group range and
    `se00`/`se01` count as single values.
27. **A non-string JSON set passes a null string to `cm_parse_clear`.** `_json_parser_execute` calls
    `cm_parse_clear(*nv->stringp)` for every set; for numbers and booleans `stringp` is null, and while an alarm
    can be cleared the function reads `s[0]` from address 0 (the host crashes; the board reads its vector table).
28. **`{"dw":1}` prints from address 0.** `set_noop` tests `flags & TYPE_STRING` (a bit test with 3), so `dw`,
    `n` and `msg` with a number become strings with no string stored, and `json_serialize` copies from a null
    pointer: a crash on the host, garbage from the vector table on the board (`n` is not echoed, so only `dw`
    and `msg` show it). The `json_protocol` program leaves this request out because the simulator can't record it.
29. **The text parser reads past a trailing comma.** `_text_parser_kernal` drops commas with
    `*wr = *(++rd)`; when the comma is the last character, `rd` lands on the terminator and the loop's `rd++`
    steps past it, reading the previous line's bytes.
30. **Absent axes in the homed and probe groups.** With 6 axes, `hom` and `prb` still list U, V and W rows
    (`homu`, `prbv`...). `_axis()` finds no axis letter at either end of those tokens and returns -1, so
    `cm_get_hom` and `cm_get_prb` index `homed[-1]` and `probe_results[0][-1]`.
31. **`m48`, `froe` and `troe` can't be set.** Their table rows bind `cm_get_m48`, `cm_get_froe` and
    `cm_get_troe` as the set functions, so a set reads back the current value and changes nothing.
32. **Motor enable and step polarity can't be set or read.** `st_set_ep`, `st_set_sp`, `st_get_ep` and
    `st_get_sp` reject values `< IO_ACTIVE_LOW` and `> IO_ACTIVE_HIGH`, but `IO_ACTIVE_HIGH` is 0 and
    `IO_ACTIVE_LOW` is 1, so every value fails; a motor group read (`{"1":null}`) leaves `ep` and `sp` out.
33. **Full status report requests are ignored.** `sr_status_report_callback` sets
    `sr.status_report_request = SR_OFF` and then tests it for `SR_VERBOSE`, which can no longer be true, so only
    the `sv` setting chooses between filtered and full reports.
34. **Coolant polarity is inverted against its documentation.** `COOLANT_MIST_POLARITY` and
    `COOLANT_FLOOD_POLARITY` (and `comp`/`cofp`) say 1 = active high, but `coolant_init` passes them to
    `setPolarity` as `ioPolarity`, where 1 means active low. gQuintic has no coolant outputs, so it never shows.

35. `_exec_program_finalize` tests `flag != nullptr`, but the runtime always passes the buffer's flag array: every program stop or end turns the spindle and coolant off and resets the overrides. Upstream: synthetos/g2#527.

36. `forward_kinematics` resets `best_steps_per_unit[axis]` to -1 for every motor, so the last motor mapped to an axis sets its position, not the finest one. Upstream: synthetos/g2#525.

37. The ESC spindle's ramp-done path clears `this_change_holds_motion` after `st_request_load_move()`, which may load the next spindle command and set the flag: back-to-back spindle changes (M4 S500 after M3 S2000) hold motion only for the first. Upstream: synthetos/g2#527.

38. A rejected set in text mode (`$fv=2`, read-only) prints the row's format string unfilled (`[fv]  firmware version%16.2f`): the failed set leaves the value null, and `text_print` prints a null value's format as is. Upstream: synthetos/g2#521.

39. `_print_hom` passes `nv->value_int` (an integer) to `%2.0f`: the homing-state line prints whatever double the argument slot holds. Upstream: synthetos/g2#521.

40. A move's last segment can end at a slightly negative velocity (rounding: `v1` -0.0012 in `feature/text_mode`), so the DDA's substep increment goes negative and `substep_accumulator` (int64) overflows below its minimum: signed overflow, undefined in C, which wraps on the target and the host. The same mechanism has larger instances: a block's last segment can end off its planned exit speed (`feature/arc_edge`: 24.9784 against 24.9674 units/min), enough to put a corner 0.02% over its jerk bound once the junction fix is applied. Over about 4,300 block junctions the error is exactly 0 at the median and under 0.005 units/min at the 99th percentile. Upstream: synthetos/g2#525. Its effect on step output is removed: `st_prep_line` prepares a fixed-direction segment from speed magnitudes, so a slightly negative final velocity can no longer run the step accumulator backward or overflow it. The executor can still produce the small negative value itself.

41. The junction-acceleration cache includes jerk and the corner-speed formula multiplies by jerk again, so corner limits scale with jerk squared and at usual settings never apply: 939 per-axis velocity steps over the bound in 38 of the original 58 corpus programs. The 1022 mm/min step in `test_012_slow_moves`, previously attributed here, is the stale-hint case described under finding 48. Upstream: synthetos/g2#531; fix proposed in #533. Fixed: `cm_get_junction_vmax` now applies the axis jerk once, and the recordings and the known list were regenerated with it.

42. The PERFECT_DECELERATION shortcut is taken although the block's entry velocity is no longer the hinted one, so braking is spread over the whole block: a row of collinear segments into a stop takes 1.164 s one way and 1.303 s the other. Upstream: synthetos/g2#532; fix proposed in #534. Fixed: the shortcut is taken only when the entry velocity is the one back-planning assumed; the recordings and the known list were regenerated with it.

43. When a feedhold is synchronised at a block boundary, `_exec_aline_feedhold` (`plan_exec.cpp`) set `mr->entry_velocity = mr->segment_velocity`, the speed the previous segment started with, not the one it ended with: the next block started off its planned entry speed (860.083 against 860.042 mm/min between two chords of one arc in `feature/arc_edge`, where a malformed arc raises an alarm while the earlier arc is still running). Found by the sim's corner check on the junction-corrected recordings; a small standalone program did not reproduce it. Fixed: a new block keeps the entry speed it was given (the previous block's exit speed), and a block already under way brakes from the end speed of the last segment prepared. Two programs move differently: `feature/arc_edge` (the entry is 860.042 mm/min, and the hold emits one X step pulse fewer) and `feature/feedhold_combos` (a hold that lands on a head-to-body transition no longer steps back from 999.999 to 999.996 mm/min; later segment step fractions and 11 reported positions shift by at most 0.00002 mm, with no change in timing or event order).

44. **Nested JSON messages copy overlapping strings.** `nv_copy_string` (`config.cpp:605`) calls `strcpy`
    with source and destination overlapping by one byte on the nested G-code JSON message path in
    `tinyg2/test_008_json`. AddressSanitizer reports it through `_get_nv_pair` → `json_parser` →
    `gcode_parser` → `gc_run_gc`. A Cortex-M7 `-Os` build emits a corrupted message where the strict host
    build emits `squares`. The PC `-O0` build also reproduces corruption (`s1,0,22`):

    ```sh
    make -C sim -j4 unoptimized
    sim/build-unoptimized/g2core-sim sim/corpus/tinyg2/test_008_json.gcode \
      --setup sim/corpus/_setup.gcode --out sim/build-unoptimized/json-message.jsonl
    ```

    The copy is undefined behavior regardless of its apparent result. Not yet filed.
45. **Configuration token stripping copies overlapping memory.** `nv_get_nvObj` (`config.cpp:530`) shifts a
    token left with `strcpy`; the source is one byte into the destination. `feature/json_protocol` and
    `feature/text_mode` expose it through group lookup (`get_grp` → `nv_get_nvObj`). Not yet filed.

46. **M50 and M50.1 are accepted without changing overrides.** Their execution blocks in
    `gcode_parser.cpp:943–947` and control implementations are commented out. Status 0 does not
    mean a factor or enable flag changed. `feature/override_controls` records the read-back.
47. **M49 does not disable motion overrides.** The master flag reads back 0, but
    `plan_zoid.cpp:143–149` applies `fro`/`tro` without consulting it. Both feed and traverse remain
    scaled. The individual enable setters are independently blocked by finding 31.
48. **A stale MIXED_DECELERATION hint makes speed jump at block entry.**
    `plan_zoid.cpp:219–237` assumes entry equals cruise and emits a body-plus-tail profile without
    checking that assumption. Two collinear moves, `G1 X20 F300` then `G1 X30 F600`, produce a
    300-to-600 mm/min step. No override or interruption is required. `feature/override_feed_jump`
    is the reduced reproducer; `override_jump` covers a timed factor change. Related to finding 42,
    but a different shortcut and consequence. Upstream: synthetos/g2#535. Fixed: the shortcut is taken only when the entry velocity equals the cruise velocity.

The [override report](override-tests.md) and [hint audit](override-hint-audit.md) document the new
cases and a guard experiment. Finding 48 is fixed; 46 and 47 are not.
With jerk applied once at junctions (finding 41 fixed), both planner shortcuts guarded against a changed entry
speed (findings 42 and 48 fixed), step segments prepared from speed magnitudes and the feedhold entry speed
taken from the right segment (finding 43 fixed), the 88-program known set has 6 entries: one small end-of-block
residual in `feature/arc_edge` (finding 40) and five intentional abrupt stops. Before the junction fix the set
had 964 entries.

## Sanitizer coverage

The separate report job recovers after instrumented errors to expose later diagnostics. Its reviewed set
maps planner command value/flag overreads and invalid boolean loads to finding 15, signed DDA accumulator
overflow to finding 40, and the two overlapping-copy sites to findings 44 and 45. A report after earlier
undefined behavior is evidence to investigate, not proof of an independent cause. Raw logs are retained.

Findings 27 and 28 are not fixed or suppressed. The null string read in `cm_parse_clear` requires
`safety_manager->can_clear()` and a non-string set at the same time; the corpus does not exercise that
failing combination. It deliberately omits numeric `dw`/`msg` requests. Its numeric `n` request is not
echoed and therefore does not exercise the null string serialization. The host substitution for finding 2
applies only to planner command arrays and does not bypass either JSON path.

## Not covered yet

- Board comparison of the step hash (see "Matching the firmware's arithmetic").
- Programs that exercise the remaining TinyG2 tests (45 more converted, not in the corpus; see [measured coverage and cost](coverage-legacy.md); `test_009` is replaced
  by the shorter `feature/inverse_time`, because its F0.01 inverse-time moves take hours of machine time).

### Soft-limit cases

See [soft-limit regression cases](soft-limit-tests.md) for the 20 additional programs, two soft-limit
defect candidates, and newly exercised sanitizer finding 30. The motion-limit violation set is unchanged.

### Compiler-dependent overlap diagnostics

Findings 44 and 45 are reported by GCC 16's AddressSanitizer, not by the CI
compiler (GCC 14.2.0); GCC 13 does not report them either. They remain defects even when an instrumented build does not report
them. The sanitizer known set records the reviewed CI compiler and actual observed
sites; differences on other compilers remain visible but are not judged against it.

## Stable names and documentation counts

The serialized `harness` field and `HARNESS_VERSION` identifier remain the format
version; renaming the field would invalidate every reference. Existing test-file
names and test identifiers containing `harness` or `golden` are retained for
script compatibility; prose uses simulator and reference recording. Serial port,
control-flow branch and controller task refer to actual firmware concepts.

Corpus counts are checked against the files by `test_documentation.py`. Trace
counts describe the default optimized build; optional trace-build tests derive
them from object symbols using `gen_traces.sets()`. Historical coverage counts
are explicitly measurements of the named earlier corpus, not current totals.
