// SPDX-License-Identifier: GPL-2.0-only
// Copyright (c) 2026 Riley Porter
/*
 * trace_cycles.h - the cycles trace (--trace-cycles FILE): every call into the homing and probing cycles
 * (cycle_homing.cpp, cycle_probing.cpp) from another module, every call they make out, and how the canonical
 * machine's state changes. Same records as the canonical-machine trace (trace_cm.h): sync, enter, call, exit,
 * with the active machine's state.
 *
 * Entries: the cycle starts (G28.2, G28.4, G38.x from the parser), cm_abort_homing / cm_abort_probing (from
 * feedhold), the per-pass callbacks when a cycle is running (idle passes are not recorded), and two the simulator
 * records itself:
 *   "din_internal" [value, edge, input]   an input changed (the pin interrupt's dispatch to the internal
 *                                         handlers, where homing and probing listen); returns 1 if handled
 *   "cm_exec" [callback]                  a cycle's queued callback ran (_homing_axis_move_callback,
 *                                         _motion_end_callback), from the planner's runtime
 * Identical consecutive entry groups (the callbacks polling while a move runs) are written once, followed by
 * {"t":"repeat","n":N}: N more of the same group.
 * State: the active canonical machine (as trace_cm.h) plus "kn.motor_map" and "kn.hold_motor" (homing holds
 * motors while it squares a multi-motor axis).
 * Calls out that return data by pointer are recorded by value: get_status_message returns its text, en_get_encoder_snapshot_vector returns the
 * snapshot's steps, and kn_forward_kinematics returns its output array (its second argument is "out").
 */
#ifndef TRACE_CYCLES_H_ONCE
#define TRACE_CYCLES_H_ONCE

#include <cstdio>
#include <string>

namespace ytrace {

void open(FILE *f);
/// Write any pending repeat record (call before the process exits).
void close();
bool entry_recording();
bool import_recording();
void begin_entry(const char *fn, const std::string &args);
void end_entry(const std::string &ret);
void begin_import();
void end_import(const char *fn, const std::string &args, const std::string &ret);

/// cm_homing_cycle_callback() would return at once (not homing).
bool homing_callback_idle();
/// cm_probing_cycle_callback() would return at once (not probing, no probe waiting).
bool probing_callback_idle();
/// `name` is one of the cycles' queued callbacks.
bool is_cycle_callback(const std::string &name);

}  // namespace ytrace

#endif
