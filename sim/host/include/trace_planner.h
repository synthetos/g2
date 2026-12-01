// SPDX-License-Identifier: GPL-2.0-only
// Copyright (c) 2026 Riley Porter
/*
 * trace_planner.h - the planner trace (--trace-planner FILE): every call into the planner/exec unit (planner.cpp,
 * plan_line.cpp, plan_zoid.cpp, plan_exec.cpp, and cycle_feedhold.cpp, which writes planner and runtime state
 * directly) from another module, with the DDA tick, every call it makes out
 * (st_prep_* segments, cm callbacks, encoder reads), and how the state it shares changes.
 *
 *   {"t":"sync","d":{...}}                                   shared state changed outside an entry (first: all)
 *   {"t":"enter","k":<tick>,"f":"mp_exec_move","a":[...]}    a call into the unit, at DDA tick k
 *   {"t":"call","f":"st_prep_line","a":[...],"r":0,"d":{...}} a call it made out
 *   {"t":"exit","r":0,"d":{...}}                              it returned; "d": shared state it changed
 *   {"t":"call",...,"n":[{"t":"sync",...},{"t":"enter",...},{"t":"call",...},{"t":"exit",...},...]}
 *                                                              a call out that re-entered the unit (feedhold ->
 *                                                              coolant/canonical machine -> mp_queue_command or
 *                                                              mp_aline): those entries, each with the state
 *                                                              change since the call began or the previous one,
 *                                                              and their own calls out
 *   {"t":"repeat","p":2,"n":N}                                the last p entry groups repeat N more groups,
 *                                                              each at the same tick spacing as its original
 *   {"t":"warn","m":"..."}                                    the simulator's planner-callback filter was wrong
 *   "irq":1 on an enter record                                the entry was made inside a tick's interrupts (an
 *                                                              input handler, the exec and loader interrupts)
 *   {"t":"busy","k":<tick>,"v":0|1}                           is_a_toolhead_busy()'s answer changed (the
 *                                                              stepper holds loads while a spindle ramps); it
 *                                                              starts at 0
 *   {"t":"load","k":<tick>}                                   st_request_load_move() from outside the stepper (a
 *                                                              spindle's ramp has finished)
 *
 * An entry group is an enter record, its calls and its exit (with any sync before it). While moving, g2core
 * polls: the planner callback requests a forward plan every pass, and the forward plan finds nothing to do.
 * Those identical groups are run-length encoded; a replay still runs every one.
 *
 * Shared state is both canonical machines (trace_cm.h; cm1's fields plain, cm2's as "cm2:...", and which one is
 * active as "cm"; feedhold writes both) plus the kinematics object ("kn.*") and which planner is active ("mp"). The unit's own state (queue, runtime) is not recorded: a replay must reproduce it from the
 * entries, and the calls out (above all every segment) check it.
 *
 * Entries leave out pure getters (mp_get_*, mp_planner_is_full, ...) and the main-loop mp_planner_callback()
 * calls that take its trivial early exit (100,000 per simulated second), and cm_operation_runner_callback() calls
 * with nothing to do; the simulator predicts those exactly,
 * and writes a "warn" record if a call it skipped changed anything.
 */
#ifndef TRACE_PLANNER_H_ONCE
#define TRACE_PLANNER_H_ONCE

#include <cstdio>
#include <string>

namespace ltrace {

void open(FILE *f);
/// Write any pending repeat record (call before the process exits).
void close();

/// A record for the stepper's environment: "busy0"/"busy1" (the toolhead's answer changed) or "load" (a load request from
/// outside the stepper, the spindle's ramp completing), at the current tick.
void note(const char *kind);
bool entry_recording();
bool import_recording();
void begin_entry(const char *fn, const std::string &args);
void end_entry(const std::string &ret);
void begin_import();
void end_import(const char *fn, const std::string &args, const std::string &ret);

/// cm_operation_runner_callback() would return at once (no request pending, no action queued).
bool operation_runner_idle();
/// mp_planner_callback() is about to take its trivial early exit (nothing to record).
bool planner_callback_trivial();
/// After a skipped callback: report if it changed planner state after all.
void check_skipped_callback(bool before_matches_after);

/// A fingerprint of the state mp_planner_callback() can change, for check_skipped_callback().
std::string planner_callback_fingerprint();

}  // namespace ltrace

#endif
