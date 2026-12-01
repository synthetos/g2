<!-- SPDX-License-Identifier: GPL-2.0-only -->
<!-- Copyright (c) 2026 Riley Porter -->

# Parser and modal-group coverage inventory

This lists every canonical G/M spelling in the active switch tables, plus conditional Marlin codes below. “Requested” is lexical evidence from executable corpus text, with parenthesized and semicolon comments removed; it is not a claim that every request passed validation or that all parameter branches are covered. The per-program gcov files establish executed dispatch/function lines. Shared aliases cannot be distinguished by a shared source line alone. Parameters and invalid spellings remain separate behavioral gaps.

| Code | Meaning | Requested by | Missing scenario / test cost / oracle |
|---|---|---|---|
| `G0` | rapid | `feature/arc_edge`, `feature/arcs_planes`, `feature/commands` (+36) | Numerical boundaries and every interruption phase; medium; recording + motion limits. |
| `G1` | linear feed | `feature/diagnostics`, `feature/dwells`, `feature/feedhold_combos` (+46) | Numerical boundaries and every interruption phase; medium; recording + motion limits. |
| `G2` | clockwise arc | `feature/arc_edge`, `feature/arcs_planes`, `feature/halt_clear` (+7) | Numerical boundaries and every interruption phase; medium; recording + motion limits. |
| `G3` | counterclockwise arc | `feature/arc_edge`, `feature/arcs_planes`, `feature/parser_edge` (+8) | Numerical boundaries and every interruption phase; medium; recording + motion limits. |
| `G4` | dwell | `feature/dwells`, `feature/motor_power`, `feature/parser_edge` (+6) | Basic request present; parameter/state combinations remain; low–medium; recording. |
| `G10` | offset/tool data (L1/L2/L10/L20) | `feature/offsets`, `feature/parser_edge`, `tinyg2/test_013_coordinate_offsets` | Boundary/invalid values and combinations with moving overrides; low–medium; recording/read-back. |
| `G17` | XY plane | `feature/arc_edge`, `feature/arcs_planes`, `feature/feedhold_combos` (+22) | Basic request present; parameter/state combinations remain; low–medium; recording. |
| `G18` | XZ plane | `feature/arc_edge`, `feature/arcs_planes`, `feature/parser_edge` (+1) | Basic request present; parameter/state combinations remain; low–medium; recording. |
| `G19` | YZ plane | `feature/arc_edge`, `feature/arcs_planes`, `feature/parser_edge` | Basic request present; parameter/state combinations remain; low–medium; recording. |
| `G20` | inches | `feature/arc_edge`, `feature/jogging`, `feature/offsets` (+6) | Basic request present; parameter/state combinations remain; low–medium; recording. |
| `G21` | millimeters | `feature/arc_edge`, `feature/arcs_planes`, `feature/diagnostics` (+41) | Basic request present; parameter/state combinations remain; low–medium; recording. |
| `G28` | go to stored G28 position | `feature/parser_edge`, `tinyg2/test_013_coordinate_offsets` | Basic request present; parameter/state combinations remain; low–medium; recording. |
| `G28.1` | store G28 position | `feature/parser_edge` | Basic request present; parameter/state combinations remain; low–medium; recording. |
| `G28.2` | home and set coordinates | `feature/homing`, `feature/parser_edge` | X only; other axes, gantry and failure paths; medium; recording + endpoint/read-back. |
| `G28.3` | set absolute origin | `feature/parser_edge` | Boundary/invalid values and combinations with moving overrides; low–medium; recording/read-back. |
| `G28.4` | home without setting coordinates | `feature/parser_edge` | X only; other axes, gantry and failure paths; medium; recording + endpoint/read-back. |
| `G30` | go to stored G30 position | `feature/feedhold_zlift`, `feature/parser_edge` | Basic request present; parameter/state combinations remain; low–medium; recording. |
| `G30.1` | store G30 position | `feature/parser_edge` | Basic request present; parameter/state combinations remain; low–medium; recording. |
| `G38.2` | probe toward, error on miss | `feature/probing`, `feature/tram` | Mainly Z; other axes, starting-state/errors; medium; recording + read-back. |
| `G38.3` | probe toward, no error on miss | `feature/parser_edge`, `feature/probing` | Mainly Z; other axes, starting-state/errors; medium; recording + read-back. |
| `G38.4` | probe away, error on miss | `feature/probing` | Mainly Z; other axes, starting-state/errors; medium; recording + read-back. |
| `G38.5` | probe away, no error on miss | **none** | Add a focused valid request and error variant; low; recording. |
| `G40` | accepted no-op cutter-compensation cancel | `feature/parser_edge`, `tinyg2/gcode_bigcircle_smallcircle`, `tinyg2/gcode_drift_pattern` (+10) | Basic request present; parameter/state combinations remain; low–medium; recording. |
| `G43` | set tool-length offset | `feature/offsets`, `feature/parser_edge` | Boundary/invalid values and combinations with moving overrides; low–medium; recording/read-back. |
| `G43.2` | add tool-length offset | `feature/offsets`, `feature/parser_edge` | Boundary/invalid values and combinations with moving overrides; low–medium; recording/read-back. |
| `G49` | cancel tool-length offset | `feature/offsets`, `feature/parser_edge`, `tinyg2/test_001_smoke` (+5) | Boundary/invalid values and combinations with moving overrides; low–medium; recording/read-back. |
| `G53` | absolute machine-coordinate override | `feature/parser_edge`, `tinyg2/test_013_coordinate_offsets` | Boundary/invalid values and combinations with moving overrides; low–medium; recording/read-back. |
| `G54` | coordinate system 1 | `feature/offsets`, `feature/parser_edge`, `tinyg2/test_005_dwell` (+5) | Boundary/invalid values and combinations with moving overrides; low–medium; recording/read-back. |
| `G55` | coordinate system 2 | `feature/offsets`, `feature/parser_edge`, `tinyg2/test_005_dwell` (+5) | Boundary/invalid values and combinations with moving overrides; low–medium; recording/read-back. |
| `G56` | coordinate system 3 | `feature/offsets`, `feature/parser_edge` | Boundary/invalid values and combinations with moving overrides; low–medium; recording/read-back. |
| `G57` | coordinate system 4 | `feature/parser_edge` | Boundary/invalid values and combinations with moving overrides; low–medium; recording/read-back. |
| `G58` | coordinate system 5 | `feature/parser_edge` | Boundary/invalid values and combinations with moving overrides; low–medium; recording/read-back. |
| `G59` | coordinate system 6 | `feature/parser_edge` | Boundary/invalid values and combinations with moving overrides; low–medium; recording/read-back. |
| `G61` | exact path | `feature/parser_edge` | Basic request present; parameter/state combinations remain; low–medium; recording. |
| `G61.1` | exact stop | `feature/parser_edge` | Basic request present; parameter/state combinations remain; low–medium; recording. |
| `G64` | continuous path | `feature/parser_edge`, `tinyg2/gcode_bigcircle_smallcircle`, `tinyg2/gcode_infinity_002` (+2) | Basic request present; parameter/state combinations remain; low–medium; recording. |
| `G80` | cancel motion mode | `feature/parser_edge`, `tinyg2/test_001_smoke`, `tinyg2/test_004_arcs__test_arcs` (+4) | Numerical boundaries and every interruption phase; medium; recording + motion limits. |
| `G90` | absolute distance | `feature/arc_edge`, `feature/arcs_planes`, `feature/diagnostics` (+41) | Basic request present; parameter/state combinations remain; low–medium; recording. |
| `G90.1` | absolute arc-center distance | `feature/arc_edge`, `feature/parser_edge` | Basic request present; parameter/state combinations remain; low–medium; recording. |
| `G91` | incremental distance | `feature/offsets`, `feature/parser_edge` | Basic request present; parameter/state combinations remain; low–medium; recording. |
| `G91.1` | incremental arc-center distance | `feature/arc_edge`, `feature/parser_edge` | Basic request present; parameter/state combinations remain; low–medium; recording. |
| `G92` | set temporary offsets | `feature/offsets`, `feature/parser_edge`, `tinyg2/gcode_bigcircle_smallcircle` (+7) | Boundary/invalid values and combinations with moving overrides; low–medium; recording/read-back. |
| `G92.1` | reset temporary offsets | `feature/offsets`, `feature/parser_edge` | Boundary/invalid values and combinations with moving overrides; low–medium; recording/read-back. |
| `G92.2` | suspend temporary offsets | `feature/offsets`, `feature/parser_edge` | Boundary/invalid values and combinations with moving overrides; low–medium; recording/read-back. |
| `G92.3` | resume temporary offsets | `feature/offsets`, `feature/parser_edge` | Boundary/invalid values and combinations with moving overrides; low–medium; recording/read-back. |
| `G93` | inverse-time feed | `feature/arc_edge`, `feature/inverse_time`, `feature/parser_edge` | Basic request present; parameter/state combinations remain; low–medium; recording. |
| `G94` | units/minute feed | `feature/arc_edge`, `feature/inverse_time`, `feature/parser_edge` | Basic request present; parameter/state combinations remain; low–medium; recording. |
| `M0` | program stop | **none** | Add a focused valid request and error variant; low; recording. |
| `M1` | same PROGRAM_STOP dispatch as M0 | **none** | Add a focused valid request and error variant; low; recording. |
| `M2` | program end | `feature/parser_edge`, `tinyg2/test_001_smoke`, `tinyg2/test_011_small_moves` (+1) | Basic request present; parameter/state combinations remain; low–medium; recording. |
| `M3` | spindle CW | `feature/parser_edge`, `feature/spindle_coolant_sync`, `feature/text_mode` (+7) | Basic request present; parameter/state combinations remain; low–medium; recording. |
| `M4` | spindle CCW | `feature/parser_edge`, `feature/spindle_coolant_sync`, `tinyg2/test_001_smoke` (+2) | Basic request present; parameter/state combinations remain; low–medium; recording. |
| `M5` | spindle off | `feature/parser_edge`, `feature/spindle_coolant_sync`, `feature/text_mode` (+7) | Basic request present; parameter/state combinations remain; low–medium; recording. |
| `M6` | tool change | `feature/parser_edge`, `tinyg2/gcode_bigcircle_smallcircle`, `tinyg2/gcode_debug_tests` (+5) | Basic request present; parameter/state combinations remain; low–medium; recording. |
| `M7` | mist on | `feature/parser_edge`, `feature/spindle_coolant_sync`, `tinyg2/test_001_smoke` (+1) | Basic request present; parameter/state combinations remain; low–medium; recording. |
| `M8` | flood on | `feature/parser_edge`, `feature/spindle_coolant_sync`, `tinyg2/test_001_smoke` (+2) | Basic request present; parameter/state combinations remain; low–medium; recording. |
| `M9` | coolant off | `feature/parser_edge`, `feature/spindle_coolant_sync`, `tinyg2/test_001_smoke` (+2) | Basic request present; parameter/state combinations remain; low–medium; recording. |
| `M30` | program end | `feature/offsets`, `feature/spindle_coolant_sync`, `tinyg2/gcode_bigcircle_smallcircle` (+13) | Basic request present; parameter/state combinations remain; low–medium; recording. |
| `M48` | enable overrides | `feature/parser_edge` | No motion under an active changed override; medium; recording + limits A/B (F planned). |
| `M49` | disable overrides | `feature/parser_edge` | No motion under an active changed override; medium; recording + limits A/B (F planned). |
| `M50` | parsed feed override control; execution disabled (46) | `feature/parser_edge` | No motion under an active changed override; medium; recording + limits A/B (F planned). |
| `M50.1` | parsed traverse override control; execution disabled (46) | `feature/parser_edge` | No motion under an active changed override; medium; recording + limits A/B (F planned). |
| `M51` | spindle override control | `feature/parser_edge` | No motion under an active changed override; medium; recording + limits A/B (F planned). |
| `M60` | same PROGRAM_STOP dispatch as M0 | **none** | Add a focused valid request and error variant; low; recording. |
| `M100` | synchronized JSON command | `feature/parser_edge` | Basic request present; parameter/state combinations remain; low–medium; recording. |
| `M100.1` | asynchronous JSON command | `feature/parser_edge` | Basic request present; parameter/state combinations remain; low–medium; recording. |
| `M101` | wait for JSON condition | `feature/parser_edge` | Basic request present; parameter/state combinations remain; low–medium; recording. |

## Conditional code, not compiled here

With `MARLIN_COMPAT_ENABLED=false`, G29 and M18/M20/M21/M22/M23/M82/M83/M84/M85/M104/M105/M106/M107/M108/M109/M110/M111/M114/M115/M117/M140/M190/M205 are excluded. Their SD, extruder, temperature, fan and protocol behaviors need a separate Marlin/board build, not another default corpus program. U/V/W axis words are likewise excluded at AXES=6. G41/G42, G98/G99 and G95 are not accepted by the active parser despite some being named in enum comments or commented-out code. Fractional spellings outside the explicit point-code switches are not separately validated: the primary switch casts to uint8_t.

## Every declared modal group

| Group | Active dispatch | Coverage limitation |
|---|---|---|
| G0 | G10, G28/G28.1, G30/G30.1, G92 | Present; axis-word conflict validation is commented out. |
| G1 | G0/G1/G2/G3/G80 | Present; stale modal flags are finding 10. |
| G2 | G17/G18/G19 | All planes present. |
| G3 | G90/G90.1/G91/G91.1 | Both linear and arc-center modes present. |
| G5 | G93/G94 | Both present; extreme inverse-time values need bounded cases. |
| G6 | G20/G21 | Both present; changed feed/offset interactions need more cases. |
| G7 | None: G40 is a no-op; G41/G42 unsupported | Declared group has no active SET_MODAL call. |
| G8 | G43/G43.2/G49 use SET_NON_MODAL | Declared group has no active SET_MODAL call. |
| G9 | None: G98/G99 unsupported | Declared group has no active dispatch. |
| G12 | G54–G59 | See per-code requests above; shared offset machinery does not validate every slot. |
| G13 | G61/G61.1/G64 | All requested; short-move/junction boundaries remain. |
| M4 | M0/M1/M60 and M2/M30 | M1 aliases PROGRAM_STOP; cm_optional_program_stop itself is never called by this parser. |
| M6 | M6 uses SET_NON_MODAL | Declared group has no active SET_MODAL call. |
| M7 | M3/M4/M5 | ESC mode present; PWM/laser and failure cases outside this configuration. |
| M8 | M7/M8/M9 | Commands present, but default board has no coolant output mapping. |
| M9 | M48/M49/M50/M50.1/M51 | Requests present; effective override while moving absent. |

The line-number/checksum syntax is already present in `feature/parser_edge`; the checksum verification remains unreachable because of finding 11. Adding another checksummed line alone does not fix that coverage gap.
