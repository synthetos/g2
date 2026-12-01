<!-- SPDX-License-Identifier: GPL-2.0-only -->
<!-- Copyright (c) 2026 Riley Porter -->

# Simulator source notices

Adapted source retains its original copyright, GPLv2 terms and any component
linking exception. An SPDX-only GPL notice is insufficient for those portions.
The notices are copied verbatim, including the `2015 - 2107` year printed in
upstream `board/gquintic/board_gpio.cpp`. A linking exception is retained only
where the source provides one; `g2core/main.cpp`, for example, has none.

The following inventory covers every file under `sim/host/`. Paths below are
relative to that directory; firmware paths are relative to the repository root.

| Files | Origin and notice |
| --- | --- |
| `src/board_hardware.cpp` | Adapted `g2core/board/gquintic/0_hardware.cpp`; original notice restored, including configuration getters and text printers |
| `include/hardware.h` | Adapted `g2core/board/gquintic/hardware.h`; original notice restored |
| `src/board_gpio.cpp`, `include/board_gpio.h` | Corresponding `g2core/board/gquintic/` files; original notices restored |
| `include/board_stepper.h` | Adapted `g2core/board/gquintic/board_stepper.h`; original notice restored |
| `src/board_stubs.cpp` | Board motor-object definitions and main debug pins; notices restored from `g2core/board/gquintic/board_stepper.cpp` and `g2core/main.cpp` |
| `src/globals.cpp`, `src/main.cpp` | Status-message helper, globals and initialization sequence from `g2core/main.cpp`; original notice restored |
| `include/MotatePins.h` | Adapted Motate `MotatePins.h`; existing Robert Giseburt notice and exception retained |
| `include/MotateTimers.h` | Adapted Motate `SamTimers.h`; existing notice and exception retained |
| `include/MotateUtilities.h` | Adapted corresponding Motate header; existing notice and exception retained |
| `include/host_gpio.h` | Adapted `g2core/gpio.h`; existing notice and exception retained |
| `include/host_motor.h` | Adapted `g2core/device/trinamic/tmc2130.h`; existing notice and exception retained |
| `src/trace_planner.cpp`, `src/upstream_fixes.cpp` | Planner private-state descriptions / allocation adaptation from `g2core/planner.cpp`; existing notice retained |
| `src/xio_host.cpp` | Adapted `g2core/xio.cpp`; existing notice retained |
| `src/libm_musl.cpp` | MIT and SunPro; see [math provenance](math-provenance.md) |
| `include/MotateDebug.h`, `include/MotatePower.h` | New empty/include-only host stand-ins; GPLv2 |
| `include/format.h`, `src/format.cpp`, `src/config_dump.cpp` | New JSON formatting and symbol/configuration export code; GPLv2 |
| `include/meta_record.h`, `src/meta_record.cpp`, `src/meta_motion.cpp` | New read-only metadata observers; GPLv2 |
| `include/recorder.h`, `src/recorder.cpp` | New recording and call-interception code; GPLv2 |
| `include/switches.h`, `src/switches.cpp` | New simulated position-triggered switches; GPLv2 |
| `src/spin_waits.cpp` | New wrappers advancing the simulated clock during waits; GPLv2 |
| `src/temperature_stub.cpp` | New no-op host implementations of temperature interfaces; GPLv2 |
| `src/sanitizer_bases.cpp` | New fail-fast definitions for missing upstream base methods; GPLv2 |
| `include/trace_line.h`, `src/trace_line.cpp` | New trace argument rendering; GPLv2 |
| `include/trace_parser.h`, `src/trace_parser.cpp` | New parser observers; GPLv2 |
| `include/trace_cm.h`, `src/trace_cm.cpp` | New canonical-machine observers; GPLv2 |
| `include/trace_cycles.h`, `src/trace_cycles.cpp` | New cycle observers; GPLv2 |
| `include/trace_planner.h` | New observer interface; GPLv2 |
| `src/trace_wraps.cpp`, `trace_wraps.mk` | Generated simulator wrappers and linker arguments; source generator is `scripts/gen_traces.py`, GPLv2 |

Observer code refers to firmware types, fields and interfaces without copying
the motion algorithms. New no-op implementations are distinguished from adapted
implementations above. The audit also compared normalized multi-line sequences
against the firmware source to locate copied blocks; such matching supplements
source inspection and does not determine a file's licence by itself.
