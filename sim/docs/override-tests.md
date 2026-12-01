# Overrides during motion

Ten focused programs extend the corpus: a factor before a job; factor changes during a long line,
a short-block row and an arc; traverse factors; a request above axis headroom; a mid-move disable
attempt; route/read-back checks; and two reduced speed-step reproducers. These recordings preserve
current behavior, including defects. No motion-code fix accompanies them.

| Route | Current behavior |
|---|---|
| `{fro:factor}` / `$fro=factor` | Working feed-factor setter/read-back. The factor is used when forward planning calculates a block's ramps. It does not rebuild the already-running ramp. |
| `{tro:factor}` / `$tro=factor` | Working traverse-factor setter/read-back, likewise consumed during ramp calculation. |
| `{mfo:...}`, `{mto:...}` | Rejected with status 100: these are internal field names, not configuration tokens. |
| M48 / M49 | Accepted with status 0; sets master flag to 1 / 0, and `m48` reads it back. The motion ramp code never consults that flag, so M49 does not disable either factor. M48 after M49 changes the flag back but has no additional motion effect. |
| M50 Pn / M50 P0 / M50 | Accepted with status 0, but no effect on factor or feed-enable flag. The parser's execution block and control implementation are commented out. |
| M50.1 Pn / M50.1 P0 / M50.1 | Accepted with status 0, but no effect on factor or traverse-enable flag, for the same reason. |
| `{m48:0}`, `{froe:0}`, `{troe:0}` | Bound to getters instead of setters (finding 31); return existing values without changing them. These routes cannot enable/disable the factors. |
| M51 | Spindle override, not traverse override. It is not the route for the motion tests here. |
| Initialization / program end | Resets master and individual enables to true and both factors to 1. |

A 10 mm F600 line takes 1.11167269 seconds at factor 1 and 2.07896481 seconds at factor 0.5.
M49 leaves the latter duration and approximately 300 mm/min cruise unchanged despite `m48=0`.
M49 followed by M48 also leaves it unchanged. Traverse at factor 0.5 similarly cruises at 500
instead of 1000 mm/min regardless of the master flag (1.30194269 seconds for the same 10 mm).
These observations agree on both engines. Floating-point endpoint-speed tails remain visible;
“300” here describes the cruise, not a new numerical tolerance.

## Findings exposed

- **Finding 46: parsed override controls do nothing.** `gcode_parser.cpp:943–947` omits calls for M50/M50.1;
  their implementations in `canonical_machine.cpp` are commented out. Minimal probe: M50 P0.5,
  read `fro`, then move. It returns success, reads factor 1, and runs at the unmodified feed.
  The traverse analogue behaves the same. `override_controls` pins this behavior.
- **Finding 47: master disable does not disable motion overrides.** `canonical_machine.cpp:1466–1471`
  changes the flag, but `plan_zoid.cpp:143–149` selects factors solely from `mfo_enable`/`mto_enable`.
  Minimal probe: `{fro:0.5}`, M49, `G1 X10 F600`; read-back is disabled but the move runs at half feed.
  `override_disable` exercises the attempt during motion; traverse probes confirm the same condition.
- **Finding 48: stale MIXED_DECELERATION hint causes a speed step at block entry.**
  `plan_zoid.cpp:219–237` emits a body-plus-tail ramp without checking entry equals cruise.
  `override_jump` reduces the timed override case; `override_feed_jump` reduces it further to
  `G1 X20 F300` then `G1 X30 F600`, without any override, alarm or feedhold. Incoming entry is
  approximately 300, but the body starts at approximately 600. The measured X velocity step is
  299.99997 mm/min against a 97.4278579 mm/min bound. Both #533 and #534 leave it present.
  It is related to finding 42's stale-hint family but has a different consequence. See the
  [complete hint audit](override-hint-audit.md).

The reviewed speed-step entries carry finding 48, their own kind and a relationship to 42;
they are not assigned to finding 41 merely because check A detects them.
No tolerance is widened and no entry is excluded.

## Independent checks

The symmetry checker retains its original controls and adds the short-collinear-stop and low-feed
square paths at fixed factors 0.5 and 2.0. Static factors make forward/reverse comparisons meaningful;
timed changes remain corpus tests rather than pretending their time-reversed command schedule is
an equivalent motion demand. The two additional short-collinear pairs fail under the original
planner and pass with #534, so they belong to finding 42. Both square controls pass.

The factor-above-headroom program requests F800 times 2 against default X/Y feed caps of 1000.
It reaches the cap rather than the requested 1600. This observation does not replace the broader
independent velocity-cap check planned for the checker. Its right-angle junctions still expose
finding 41 until #533 is applied.

The added programs and all existing programs must also compare against the other engine's original
recordings with its matching identity selected. An identity mismatch is not removed by editing
captures or weakening comparison.

## Coverage added by these ten programs

The combined 68-program measurement covers 4858 / 5976 compiled `.cpp` lines and 2055 / 2960 conditional edges, versus 4858 lines and 2055 edges in the 58-program baseline. Counts use the same unique-line/CFG-edge identities as the baseline report.

No source gains a new executed line or edge. These tests expose previously untested values and
transitions through already-covered code; coverage totals alone would miss their benefit.

| Function | Lines before → after / total | Additional calls |
|---|---:|---:|
| `cm_m48_enable` | 3 → 3 / 3 | 5 |
| `cm_set_fro` | 2 → 2 / 2 | 25 |
| `cm_set_tro` | 2 → 2 / 2 | 14 |
| `mp_calculate_ramps` | 101 → 101 / 103 | 144 |
| `_get_meet_velocity` | 43 → 43 / 47 | 1 |
| `_exec_aline_head` | 23 → 23 / 29 | 1179 |
| `_exec_aline_tail` | 21 → 21 / 26 | 1486 |

The commented-out M50/M50.1 control implementations have no executable lines to cover. More calls to a fully covered setter do not prove its table binding is correct; the explicit read-back and motion probes supply that evidence.

## Validation result

All 68 programs finish and match their main references; the original 58 reference files are unchanged.
The other engine, with the upstream simulator identity selected at construction, matches all 68 main
streams and all 68 metadata streams directly. Its default identity still runs the pinned original corpus.
The limit table has 964 reviewed entries and no added, removed or changed observation after review:
953 finding-41 A entries, three finding-48 A entries, five intentional-stop C entries and three
finding-42 B entries. D and I report no violations. The ten new programs contribute 13 finding-41
entries and three finding-48 entries; the expanded generated symmetry cases add two finding-42 entries.

Sanitizers on the ten additions report only the already known signed overflow at `stepper.cpp:328`
(finding 40), in `override_arc`, `override_disable`, `override_jump` and `override_long_line`.
No new sanitizer site or kind is observed. Their reports extend the per-program baseline snapshot;
the existing site-based policy is unchanged.
