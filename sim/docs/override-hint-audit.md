# Forward-planning hint audit

The override corpus exposed a speed step that also needs no override: after `G1 X20 F300`,
`G1 X30 F600` starts at about 600 mm/min although the first block exits at about 300.
The incoming velocity passed to `mp_calculate_ramps` is correct. The `MIXED_DECELERATION`
shortcut emits no acceleration head. This is finding 48, separate from finding 42, with
an immediate speed discontinuity rather than just excess duration. No firmware fix is
part of these corpus additions.

`plan_line.cpp` back-planning supplies COMMAND_BLOCK, PERFECT_DECELERATION,
PERFECT_CRUISE and MIXED_DECELERATION. Forward planning also sets diagnostic/result hints.
The audit below refers to unmodified `g2core/plan_zoid.cpp`.

| Hint / path | Assumption at use | Guard at use | What can invalidate it / evidence |
|---|---|---|---|
| COMMAND_BLOCK, lines 123–125 | Buffer is a command, no motion ramp | Checks actual block type, not a stale hint | Override/feedhold cannot turn this check into a motion shortcut. |
| PERFECT_CRUISE (1c), lines 183–198 | Entry equals current cruise limit; body-only move | Requires `!entry_changed` and `fp_EQ(entry_velocity, bf->cruise_vmax)`; assigns both cruise and exit from entry | Changes to effective feed can invalidate the hint but force fallback. Overrides/ordinary feed changes exercise that fallback. |
| MIXED_DECELERATION (2d), lines 201–237 | Entry equals cruise, followed by a constant-speed body and braking tail | Requires entry above exit and `!entry_changed`; checks tail fits. **No entry/cruise equality check.** | Confirmed with timed factor change and with an ordinary feed increase. Correct entry is 300, newly limited cruise is 600, `entry_changed` remains false; output has zero head. A feedhold/replan that leaves the same mismatch and false flag could reach it; that statement is a source condition, not an assertion of another reproduced trigger. |
| PERFECT_DECELERATION (1d), lines 239–244 | Whole block is the minimum-length braking ramp assumed in back-planning | Entry above exit and `!entry_changed`, but no validation against the hinted entry | Existing finding 42; short collinear forward/reverse pair and factor variants reproduce. #534 adds the missing validation only to this shortcut. |
| PERFECT_ACCELERATION (1a), lines 250–270 | Whole length needed to reach the newly computed exit | Does not trust incoming hint: recomputes reachable speed from actual entry/length/jerk; compares to current exit | No analogous stale-hint use. An override or replan changes operands, not a retained shortcut precondition. |
| MIXED_ACCELERATION (2a), lines 273–297 | Head reaches current cruise, remainder is body | Does not trust incoming hint: current acceleration branch and cruise/exit test select it; computes head from actual entry | No analogous stale-hint use. There is only a debug trap for negative remainder; this audit does not establish all numerical cases safe. |
| ASYMMETRIC_BUMP / SYMMETRIC_BUMP, lines 312–359 | Head and tail fit requested cruise, otherwise meet below it | Recomputes both lengths from actual entry/exit; tests available length, otherwise solves meet velocity | Prior hint is not consumed to skip the calculation. Feedhold/override can alter inputs but not bypass it by that hint. |
| NO_HINT, ZERO_VELOCITY, ZERO_BUMP | No dedicated hint-dependent shortcut here | Fall through the same calculations; zero-length/speed checks are debug traps | Enum membership is not evidence of an independent fast path. |

The only unguarded **incoming motion-hint shortcuts** found are 1d and 2d; both have concrete
reproducers. This is not a proof that the general solver has no other defects. In particular,
findings 4/40 and the open #534 endpoint change are independent outstanding issues.

`mp_forward_plan` (`plan_exec.cpp:188–231`) supplies the runtime exit to the next block. The
reproducer's GDB trace confirms the value is about 300 at the function boundary; the speed jump
is created inside ramp selection, not by a stale value entering forward planning. The first two
blocks in the timed reproducer were planned with factor 0.5; the last was planned with factor 1.
The last carries MIXED_DECELERATION with `entry_changed=false`, then returns head length 0,
body length 9.441637, tail length 0.558363, cruise 599.999939 and exit 0.

## Scratch-only guard experiment

The experiment takes 2d only when `fp_EQ(entry_velocity, block->cruise_velocity)` is also true,
with the equivalent `fp_eq` condition in the other engine. It changes no other hint handling.
The scratch builds agree with each other across all 68 main recordings and all 68 metadata streams, comparing
integer fields exactly and serialized floating fields as their original f32 bits.

The guard removes all three new finding-48 entries. Eight programs change: `diagnostics`, `smoke`,
`test_012_slow_moves`, `override_controls`, `override_disable`, `override_feed_jump`, `override_jump`
and `override_traverse`. Every affected program retains its final signed motor positions. In the
two-move reproducer duration increases from 5.095318929 to 5.115059997 seconds as the missing
acceleration head is restored; the end remains 38,400 X steps. The timed reproducer increases
from 7.095318953 to 7.115060021 seconds; its existing two-step final offset remains, not fixed
or reclassified by this experiment.

Full measured limit counts go from 964 to 960: A 956 to 952, C stays 5 and B stays 3. This is
**not** a claim of clean motion: finding-41 corners and finding-42 time asymmetries remain.
All eight symmetry-case durations and verdicts are unchanged by this 2d guard. The separate #534
correction is still required for the three failing short-collinear symmetry cases.

The proposed condition was tested only in scratch worktrees; neither engine's committed motion
code is changed here. Changed reference timings and the still-open endpoint accuracy questions
must be reviewed before any eventual fix is adopted.
