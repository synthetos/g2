<!-- SPDX-License-Identifier: GPL-2.0-only -->
<!-- Copyright (c) 2026 Riley Porter -->

<!-- SPDX-License-Identifier: GPL-2.0-only -->
# Soft-limit regression cases

Twenty programs exercise enabled, disabled and homed-state soft-limit decisions. They pin current
behavior, including two defects described below; they do not change the motion implementation.

Each program sets its own envelope. `G28.3` establishes an absolute origin and marks the requested
axes homed when its queued callback executes. The homed-state query is scheduled at 700 ms and the
move at 800 ms, after the simulator's 400 ms startup and the origin callback. Scheduling these before
startup would execute them before the setup and test configuration and would not test the intended path.
The existing `homing` program separately exercises physical switch homing; these cases isolate the
soft-limit decision without adding a switch cycle to every boundary test.

| Programs | Setup and operation | Recorded result |
| --- | --- | --- |
| `soft_{x,y,z,a,b,c}_{min,max}` (12) | Homed axis, envelope -2 to +2, request -3 or +3 | Status 221 through 232 for the corresponding limit; no motion segments |
| `soft_inside` | Homed X, move to +1 inside [-2,+2] | Completes at 1280 X steps |
| `soft_unhomed` | Same envelope, unhomed X, request +3 | Completes; limits intentionally skip an unhomed axis |
| `soft_disabled` | Homed X, global `sl=0`, request +3 | Completes |
| `soft_equal` | Homed X, `xtn=xtm=2`, request +3 | Completes; equal endpoints disable that axis |
| `soft_min_disabled` | `xtn=-1000001`, `xtm=2`, request +3 | Completes despite the enabled maximum |
| `soft_max_disabled` | `xtn=-2`, `xtm=1000001`, request -3 | Completes despite the enabled minimum |
| `soft_arc_inside_end` | Homed XY, both envelopes [-2,+2], full circle `G3 I3 J0 P1 F60` | Completes outside the envelope, with its final endpoint inside |
| `soft_arc_outside_end` | Same envelope, `G3 X3 Y0 I1.5 J0 F60` | Completes with even the commanded endpoint outside |

Linear coordinates are millimeters; A/B/C coordinates are degrees. B/C are enabled explicitly for
their decision tests. A rejected command produces no segment, so the absence of a physical motor
mapped to an axis does not conceal whether its limit was checked. The numeric status and homed flags
are present in the recording.

## Defects exposed

Two candidates were reported for classification, with no motion fix included:

- **One disabled endpoint skips both limits.** `cm_test_soft_limits` in `canonical_machine.cpp`, lines
  892 and 895, uses `continue` for either disabled endpoint. This skips the rest of that axis's tests.
  The function's contract says either endpoint can be disabled independently. The paired programs
  show each direction of the failure; ordinary finite endpoints are correctly enforced.
- **Arcs bypass soft limits.** `_test_arc_soft_limits` in `plan_arc.cpp:579` returns `STAT_OK` with its
  entire implementation commented out. `cm_arc_feed` calls it, but neither endpoint nor extent checks
  run. The two arc programs distinguish an out-of-envelope path from an out-of-envelope endpoint.

These are soft-limit failures, not junction-limit violations. Checks A–D report zero violations for
these twenty captures. The existing 964-entry motion-limit table is unchanged apart from its program
manifest: adding a program cannot silently omit it from the gate.

The `{hom:n}` query also reaches existing **finding 30**: `cm_get_hom` at
`canonical_machine.cpp:2071` reads outside the homed array for absent U/V/W axes. The sanitizer reports
this site on all twenty programs. It is retained in the known sanitizer site list and per-program
inventory, not suppressed. The uninstrumented captures happen to report zero for those absent axes;
that observed output does not make the out-of-bounds read defined.

## Coverage and validation

Coverage combines the original 58 programs, the ten override programs and these twenty, using the
same optional coverage build and unique source-line/branch-edge identities.

| Measurement | Before | After |
| --- | ---: | ---: |
| `cm_test_soft_limits` executable lines | 3/16 | 16/16 |
| `_finalize_soft_limits` executable lines | 0/4 | 4/4 |
| `_test_arc_soft_limits` executable lines | 2/2 | 2/2 |
| All compiled `.cpp` executable lines | 4858/5976 | 4879/5976 |
| All compiled `.cpp` branch edges | 2055/2960 | 2072/2960 |

The arc stub was already fully covered; line coverage alone could not reveal its missing behavior.
The finalizer runs twelve times, one for each rejected boundary. No tolerances or exclusions were
added. Run the normal local recipe from the README to regenerate, compare and check the full corpus;
use the optional coverage and sanitizer recipes for their diagnostic inventories.
