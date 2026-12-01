// SPDX-License-Identifier: GPL-2.0-only
// Copyright (c) 2026 Riley Porter
/*
 * trace_cm.h - the canonical-machine trace (--trace-cm FILE): every call into canonical_machine.cpp from another
 * module, every call it makes out, and how its state changes.
 *
 * One JSON object per line:
 *   {"t":"sync","d":{...}}                                     state changed outside a recorded entry (queued
 *                                                              commands, JSON config, cycles); the first one is
 *                                                              the full state
 *   {"t":"enter","f":"cm_straight_feed","a":[...]}             a call into the canonical machine
 *   {"t":"call","f":"mp_aline","a":[...],"r":0,"d":{...}}      a call it made out; "d": state it changed, if any
 *   {"t":"exit","r":0,"d":{...}}                               it returned; "d": every state field that changed
 *
 * State is the active canonical machine (cm1/cm2), its G-code models (gm, gmx) and the tool table, flattened
 * to named fields (per-axis settings as arrays, "a.velocity_max": [...]). "d" holds only changed fields. The
 * replay applies sync and call diffs and compares its whole state with the exit diff.
 *
 * Entries: the functions of canonical_machine.cpp and plan_arc.cpp (one unit: the arc state lives in the
 * canonical machine) that other modules call (scripts/gen_traces.py), except per-pass getters and the nvObj_t
 * configuration accessors. cm_arc_callback runs every controller pass; the passes where
 * it returns at once without changing anything (no arc running, or the planner full) are not recorded.
 */
#ifndef TRACE_CM_H_ONCE
#define TRACE_CM_H_ONCE

#include <cstdio>
#include <string>
#include <utility>
#include <vector>

namespace ctrace {

/// Flattened state: (field name, rendered JSON value), in a fixed order.
using State = std::vector<std::pair<std::string, std::string>>;
/// The active canonical machine's state (also used by the planner trace).
State state();
/// One machine's fields (no "cm" label), keys prefixed with `prefix`; with a prefix the shared tool table is left
/// out. The planner trace renders both machines with it, because feedhold writes both.
State state_of(const struct cmMachine *machine, const char *prefix);
/// {"field":value,...} of the fields that differ from `before` ("" if none).
std::string diff(const State &before, const State &now);

/// The record logic shared by the canonical-machine and cycles traces: sync, enter, call and exit records,
/// with the active machine's state diffs (format above).
class Recorder {
  public:
    void open(FILE *f) { out = f; }
    /// Write identical consecutive entry groups once, then {"t":"repeat","n":N} (the cycles trace, whose
    /// per-pass callbacks poll while a move runs). The canonical-machine trace doesn't.
    void set_run_length(bool on) { rle = on; }
    /// Extra state fields rendered after the machine's (the cycles trace adds the kinematics' homing state).
    void set_extra_state(State (*f)()) { extra = f; }
    /// Write a pending repeat record (before the process exits).
    void close();
    /// A call into the unit should be recorded (not inside another entry or a recorded call out).
    bool entry_recording() const { return out && depth == 0 && !in_import; }
    /// A call out of the unit should be recorded (inside an entry, not inside another call out).
    bool import_recording() const { return out && depth == 1 && !in_import; }
    void begin_entry(const char *fn, const std::string &args);
    void end_entry(const std::string &ret);
    void begin_import();
    void end_import(const char *fn, const std::string &args, const std::string &ret);

  private:
    FILE *out = nullptr;
    int depth = 0;           // inside a recorded entry (nested entries are part of it)
    bool in_import = false;  // inside a recorded call out
    State last;              // state as of the last record
    State at_entry;          // state when the current entry began
    State before_import;
    bool rle = false;
    State (*extra)() = nullptr;
    State snapshot() const;
    std::string group;       // the current entry group's records
    std::string previous;    // the last group written
    unsigned long repeats = 0;
    void write(const std::string &text);
};

void open(FILE *f);

/// A call into the canonical machine should be recorded (not inside another entry or a recorded call out).
bool entry_recording();
/// A call out of the canonical machine should be recorded (inside an entry, not inside another call out).
bool import_recording();

/// cm_arc_callback(machine) will do more than return at once (an arc is running and the planner has room).
bool arc_callback_runs(const void *machine);

void begin_entry(const char *fn, const std::string &args);
void end_entry(const std::string &ret);
void begin_import();
void end_import(const char *fn, const std::string &args, const std::string &ret);

}  // namespace ctrace

#endif
