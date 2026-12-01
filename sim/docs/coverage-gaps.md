<!-- SPDX-License-Identifier: GPL-2.0-only -->
<!-- Copyright (c) 2026 Riley Porter -->

# Regression risks and the next corpus additions

This inventory accompanies the [measured coverage](coverage-summary.md),
[per-function missed regions](coverage-functions.md), [complete active parser inventory](coverage-parser.md)
and [45 legacy candidates](coverage-legacy.md). A source line being executed does not establish that its
behavior is correct. The current references intentionally preserve known firmware defects.

Cost below means writing a small deterministic program and reviewing its oracle, not merely its runtime.
A/B/C/I are the existing independent motion checks (junction steps, time symmetry, abrupt starts/stops,
step-derived versus planner direction). Velocity caps, ramp feasibility and target accuracy need additional
checks; a recording alone is not an independent physical oracle.

## Recommended first ten additions, in order

| Rank | Behavior and regression risk | Existing evidence and missing case | Cost and useful oracle |
|---:|---|---|---|
| 1 | Feed and traverse overrides during motion: profiles can violate caps or retain stale junction speeds | `parser_edge` requests override codes; the original 58-program baseline does not change an effective override while moving. Cover long line, short-block row, arc and traverse, before/mid-job/off-mid-move, including requests above axis caps. | Medium; compare recordings and A/B; add independent velocity-cap measurement. Follow-up correction: use `fro`/`tro`; M50/M50.1 do nothing (46), M49 ignores the master enable in motion (47), and enable-token setters have finding 31. M51 controls spindle, not traverse. |
| 2 | Soft-limit rejection before motion | `cm_test_soft_limits` is called 2,468 times but most limit branches are missed; `_finalize_soft_limits` is never called. | Medium; each enabled axis min/max, inside/crossing, arc excursion, homed/unhomed, disabled range; verify rejection, unchanged position and valid recovery. |
| 3 | Feedhold types and exits across move kinds | `feedhold_combos`, `feedhold_flush`, `feedhold_jobkill`, `feedhold_resume`, `feedhold_zlift` cover many line holds. The hold/exit/move cross-product is absent; `cmOperation::repack` never runs (finding 18). | Medium–high; deliberate event times during line/arc/dwell/home/probe; recording, A/C, state/position checks, sanitizer; interlock open/close and restart. |
| 4 | Configuration set/read-back and restoration | Startup writes and group queries reach many table rows, without proving setter/getter pairings. Findings 31/32 survive that coverage. | Medium; generate valid writes from the built table, read back, restore; explicit reviewed exclusions for command/side-effect/read-only entries. |
| 5 | Small-move endpoint accuracy and error accumulation | Short lines/arcs run, but reference parity can preserve a missed commanded target (findings 4/40). The deceleration fix changes a two-move endpoint by two pulses. | Medium; command targets versus signed net position per motor/block, repeated rows and reversals; distinguish aborted moves and origin resets. |
| 6 | Homing axis, switch and gantry failure modes | `homing` exercises X; `_get_next_axis` has 38 missed executable lines. Dual motors on one axis are not configured. | Medium; Y/Z/A/B/C as supported, active-at-start, no contact, failed clear/backoff, dual-motor selection; status, final coordinate and sanitizer. |
| 7 | Probe starting state, directions and misses | `probing`/`tram` exercise configured Z; `parser_edge` reaches unconfigured input finding 21. G38.5 absent; `cm_set_probe` and exception-exit path uncalled. | Medium; toward/away with and without error on miss, initially active/inactive, other supported axes, abort and recovery; result read-back plus recordings. |
| 8 | Protocol malformed numeric/string payloads under sanitizers | Existing JSON/text coverage misses numeric setters while alarm is clearable (27), and numeric `dw`/`msg` (28). | Low; small isolated sanitizer cases, valid request immediately after each, response checks. Keep undefined-behavior failures explicit. |
| 9 | Stop/end semantics and offset restoration | M2/M30 present; M0/M1/M60 absent. M1 shares M0 dispatch; it does not call the otherwise unused optional-stop helper. G54–G59, G92 and tool offsets need independent combinations. | Low; stopped/running state, offset read-back and resumed endpoint after each stop/end/reset. |
| 10 | Input action and alarm recovery matrix | Limit, alarm, shutdown, panic, reset and halt examples exist, but not each source during each motion/cycle state. | Medium; table-driven inputs with deliberate activation/deactivation, recorded state/reply and allowed next command; C identifies intentional hard stops. |

## Remaining behavior matrix

| Behavior | Current programs / limits of coverage | Missing cases, cost and oracle |
|---|---|---|
| All accepted G/M codes and declared modal groups | [Full code/group table](coverage-parser.md), distinguishing request text from executed paths and unsupported conditional codes | Low–medium per parameter/state case; recordings and independent endpoint/modal read-back. Unsupported Marlin codes require another build. |
| Work coordinates G54–G59, G10 L2/L20 | `offsets`, `test_013_coordinate_offsets`, `parser_edge`; shared handlers are reached | Every slot with absolute/incremental, inch and active motion combinations; low, transform/read-back and target check. |
| Temporary G92 offsets and G92.1/.2/.3 | `offsets`, coordinate-offset tests | Suspend/restore across M2/M30/reset and coordinate-system switch; low, read-back and endpoint. |
| Stored G28/G30 positions, G28.1/G30.1 and homing G28.2/.4 | `parser_edge`, `homing`, offset programs; finding 9's synchronization path exists | Store both slots, intermediate point and pending motion, all axes; medium, timing/order/endpoint. |
| Tool offsets G10 L1/L10, G43/G43.2/G49 | `offsets`; parsed and applied paths present | Successive tool changes, cancel/add across work systems and inches; low, read-back/target. |
| G20/G21 and G93/G94 | `offsets`, `arc_edge`, `inverse_time`, imported inverse-time requests | Unit switch under offsets and overrides; bounded extreme inverse-time feeds without a 1,800-second timeout; medium, time symmetry/feed/endpoint. |
| Arc planes and definitions | `arcs_planes`, `arc_edge`, `test_004_arcs__test_arcs`: XY/XZ/YZ, R/IJK, full circles/turns, helixes, negative R, errors | Near-zero radius/chord and huge angles, cancellation at each phase, override changes; medium, geometry/endpoints/A/B and explicit invalid replies. |
| Hold types | HOLD, ACTIONS, SKIP, SCRAM exist in source; current hold programs do not prove each with line/arc/dwell/home/probe | Explicit reachable trigger for each, with event phase recorded; medium–high, state/recording/C. Do not claim unreachable combinations are covered. |
| Hold exits | CYCLE, FLUSH, STOP, END, ALARM, SHUTDOWN, INTERLOCK, RESET_POSITION | Matrix by triggering command/input and interrupted move; medium–high, queue fate and position before restart. No-actions restart and action-queue repacking have missed paths. |
| Queue flush, job kill, cycle start | Dedicated `feedhold_flush`, `feedhold_jobkill`, `feedhold_resume`, `feedhold_combos` | Repeat during arcs and cycles, empty/full queue, pending synchronized commands; medium, execution order, state, sanitizer. |
| Hard/safe inputs | `limit_switch`, `input_alarm`, `input_shutdown`, `input_panic`, `input_reset`, `halt_clear`, interlock/hold cases | Source action table: none, stop, fast-stop, halt, cycle-start (reserved), alarm, shutdown, panic, reset, limit, interlock, internal; validate supported actions and recovery, low–medium, C/replies/state. |
| Spindle | `spindle_coolant_sync`, `test_007_Mcodes`: CW/CCW/off and synchronization | Every configured mode, override while ramping, dwell/wait and busy failures; medium, output timeline/read-back. Other physical spindle drivers need their own build. |
| Coolant | M7/M8/M9 requests present, but default board has no coolant output mapping | Map outputs, assert actual mist/flood states, pause/resume and opposite polarity (finding 34); medium, output timeline, not just accepted command. |
| Tool change | M6 in M-code/parser programs | Change with queued motion, stopped states and offsets; low, ordering and restored state. |
| JSON and text groups | `json_protocol`, `text_mode`, setup; some `sys`, motor, axis, status groups | Enumerate all built groups and writable leaves; set/read-back/restore (rank 4), not just a successful group request. Low–medium. |
| Status/queue reports and verbosity | Basic status, `sr` object handling, JSON/text verbosity in protocol programs | Every report mode, queue threshold, disabled/enabled transitions, invalid types and recovery; low, exact output/state. Job-report helpers remain uncalled. |
| Flow control and connection state | Host queue/transport substitute; controller connected/muted paths uncalled | Host-level protocol tests can cover dispatch; real backpressure/USB/serial requires transport/board tests and must not count as covered here. |
| Alarms, shutdown, panic | Dedicated input and limit programs | Every source with legal recovery sequence, clearable versus fatal state, commands while blocked, cycle in flight; medium, response/state and sanitizer. |
| Motor maps/settings/power | `motor_power`, `test_014_microsteps`, startup sets mode 2; X/Y/Z/A enabled | Alternate mapping, duplicate-axis mapping, disabled B/C, motor 5 get/set, correction thresholds and encoder functions; medium, built configuration read-back and signed endpoint. |

## Findings 1–45: what is actually exercised

“Present” means the relevant path is reached or a targeted manifestation is recorded, not that a regression
oracle proves the behavior correct. A host mitigation or omitted hardware path is explicitly different from
an unmodified firmware test. See the findings ledger in [simulator.md](simulator.md) for full descriptions.

| Finding | Corpus evidence / gap | Next oracle or reproducer |
|---:|---|---|
| 1 | No dedicated input-10 null case | Add supported input-10 configuration/action under sanitizer. |
| 2 | Queue-command call sites present; host substitutes zero arrays for null arguments | Board/native-memory model needed to assess original null behavior; host mitigation is not a firmware fix. |
| 3 | `test_007_Mcodes`; event-list host mitigation prevents hang | Isolated event-list invariant/unit test for original firmware code. |
| 4 | Short moves and endpoint residuals present; tiny-program unit test lies outside the 58-program coverage run | Independent signed target/position check and repetition (rank 5). |
| 5 | Defaults loaded at every startup; setup then enables X/Y/Z/A | Dedicated default-before-setup read-back. |
| 6 | Macro/include defect is a build issue | Compile affected configuration; runtime corpus cannot cover it. |
| 7 | All XY paths use the default Y travel setting | Read-back plus known-distance motor count. |
| 8 | Setup writes motor-5 power mode; ignored setter is reached, without a dedicated read-back | Set/get motor 5 and inspect its power transitions. |
| 9 | G28/G30 requests in `parser_edge`, stored-position handlers | Pending-motion synchronization and bounded timeout. |
| 10 | `arc_edge` modal continuation | Explicit stale-modal sequence and reply/state assertion. |
| 11 | Checksummed lines in `parser_edge`; checksum verification itself unreachable | Valid and invalid checksum acceptance test after the code path is repaired. |
| 12 | `parser_edge` unterminated comments | Error reply and following valid command. |
| 13 | `parser_edge` leading-zero numbers | Numeric interpretation and endpoint. |
| 14 | `parser_edge` fractional M spellings | Exact accepted/rejected-code table. |
| 15 | Feedhold/tool/coolant programs; sanitizer reports planner value/flag overreads and invalid bool | Site-based sanitizer inventory; per-program manifestations vary with stack layout. |
| 16 | `feedhold_zlift`/combinations use the secondary canonical machine | State/position during both machines, optionally seam trace. |
| 17 | `arc_edge` P1.5 | Turn-count validation and final geometry. |
| 18 | `cmOperation::repack` never called | Fill/wrap action queue, then require repack and observe order under sanitizer. |
| 19 | Retracted finding; `jogging` runs | Preserve jogging recording; host `pow` remains a math-library exception. |
| 20 | `limit_switch`, `input_alarm` produce wrong ^D message | Explicit alarm/recovery reply. |
| 21 | `parser_edge` G38.3 with unconfigured probe input | Error reply; valid configured probe afterwards. |
| 22 | X homing runs, but no duplicate-axis/dual-motor configuration | Two motors on X and independent switch sequence. |
| 23 | `halt_clear` | Clear/restart state and position after halt. |
| 24 | `motor_power`; copied host driver behavior | Physical Trinamic timeout path needs driver/board test. |
| 25 | Heater duplicate tokens not exercised | Build with heaters, enumerate token uniqueness. |
| 26 | `json_protocol` malformed input | Error plus valid follow-up under sanitizer. |
| 27 | Not reached: numeric setter while `can_clear` state is active is absent | Enter a clearable alarm, issue numeric setting write, retain sanitizer null-string diagnostic; do not assume recovery after UB is reliable. |
| 28 | Not reached: numeric `dw`/`msg` absent; numeric `n` is not echoed through that path | Isolated numeric `dw` and `msg` inputs with response/sanitizer capture, then valid follow-up where execution permits. |
| 29 | Trailing comma at end absent (`$Mark,=3` is a different, middle-comma case) | Terminal-comma input and following request. |
| 30 | `cm_get_hom`/`cm_get_prb` uncalled; U/V/W excluded | Direct homing/probe result group reads in applicable axis build. |
| 31 | Wrong getters reached at startup/group reads; affected setters not exercised | Set/read-back/restore override-enable rows (rank 4). |
| 32 | `st_set_ep`/`st_set_sp` startup calls and JSON/text group reads | Dedicated valid set/read-back, not merely default initialization. |
| 33 | `sr` requests in JSON/text programs | Explicit object shape/type failures and recovery. |
| 34 | Coolant commands present, no mapped output/polarity test | Configure output mapping and inverted polarity; inspect actual states. |
| 35 | M30/finalization present, stop aliases absent | M0/M1/M60 and M2/M30 state/offset differences. |
| 36 | No duplicate-axis motor mapping | Two motors mapped to one axis and reverse/missing lookup cases. |
| 37 | `spindle_coolant_sync`, `test_007_Mcodes` | Output ordering relative to motion and dwell. |
| 38 | `text_mode` attempts `$fv=2` | Read-only status and unchanged read-back. |
| 39 | `cm_print_hom` never called | Text homing-result query after a cycle. |
| 40 | `text_mode` signed overflow in sanitizer; negative final velocities also present elsewhere | Endpoint-speed/target checks and site-based sanitizer. |
| 41 | 940 baseline per-axis junction violations in 38 programs | Existing A gate and corrected-variant survey. |
| 42 | Generated `short_collinear_stop` symmetry pair, outside the 58-program coverage run | Existing B gate; preserve separate attribution. |
| 43 | Isolated junction-corrected `arc_edge` variant | Corrected-variant A measurement and boundary feedhold evidence. |
| 44 | `test_008_json`: sanitizer overlap; PC -O0 corrupts nested message | Exact reply plus sanitizer; see documented PC command. |
| 45 | `json_protocol`, `text_mode`: token-shift overlap | Sanitizer plus parsed token/reply checks. |

No corpus program or main reference is added by this measurement. The first three ranked areas are the
next implementation work; the rest remain recommendations, not silently expanded scope.

Area 1 is now implemented by the [override corpus additions](override-tests.md), which also correct the original assumed control routes and document findings 46–48. The numbers and recommendations above describe the original 58-program baseline.
