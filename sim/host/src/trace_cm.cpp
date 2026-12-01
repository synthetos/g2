// SPDX-License-Identifier: GPL-2.0-only
// Copyright (c) 2026 Riley Porter
/*
 * trace_cm.cpp - the canonical-machine trace (see trace_cm.h): state flattening, diffs, entry and call records.
 */
#include "g2core.h"
#include "canonical_machine.h"
#include "gcode.h"
#include "planner.h"
#include "trace_cm.h"
#include "trace_line.h"

#include <utility>
#include <vector>

namespace ctrace {
namespace {
const cmMachine_t *sm = nullptr;  // the machine being rendered (state_of)

void num(State &s, const char *k, long v) { s.emplace_back(k, std::to_string(v)); }
void flt(State &s, const char *k, float v) {
    std::string x;
    trace::put_float(x, v);
    s.emplace_back(k, x);
}
void floats(State &s, const char *k, const float *v, int n) {
    trace::Line l;
    l.floats(v, n);
    s.emplace_back(k, l.str());
}
template <typename T>
void ints(State &s, const char *k, const T *v, int n) {
    std::string x = "[";
    for (int i = 0; i < n; i++) { x += (i ? "," : "") + std::to_string((long)v[i]); }
    s.emplace_back(k, x + "]");
}
template <typename F>
void per_axis_f(State &s, const char *k, F get) {
    float v[AXES];
    for (int i = 0; i < AXES; i++) { v[i] = get(sm->a[i]); }
    floats(s, k, v, AXES);
}
template <typename F>
void per_axis_i(State &s, const char *k, F get) {
    long v[AXES];
    for (int i = 0; i < AXES; i++) { v[i] = (long)get(sm->a[i]); }
    ints(s, k, v, AXES);
}
template <size_t R, size_t C>
void matrix(State &s, const char *k, const float (&m)[R][C]) {
    std::string x = "[";
    for (size_t r = 0; r < R; r++) {
        trace::Line l;
        l.floats(m[r], C);
        x += (r ? "," : "") + l.str();
    }
    s.emplace_back(k, x + "]");
}

void config(State &s) {
    flt(s, "junction_integration_time", sm->junction_integration_time);
    flt(s, "chordal_tolerance", sm->chordal_tolerance);
    flt(s, "feedhold_z_lift", sm->feedhold_z_lift);
    num(s, "soft_limit_enable", sm->soft_limit_enable);
    num(s, "limit_enable", sm->limit_enable);
    matrix(s, "coord_offset", sm->coord_offset);
    floats(s, "tool_offset", sm->tool_offset, AXES);
    per_axis_i(s, "a.axis_mode", [](const cfgAxis_t &a) { return a.axis_mode; });
    per_axis_f(s, "a.velocity_max", [](const cfgAxis_t &a) { return a.velocity_max; });
    per_axis_f(s, "a.feedrate_max", [](const cfgAxis_t &a) { return a.feedrate_max; });
    per_axis_f(s, "a.jerk_max", [](const cfgAxis_t &a) { return a.jerk_max; });
    per_axis_f(s, "a.jerk_high", [](const cfgAxis_t &a) { return a.jerk_high; });
    per_axis_f(s, "a.travel_min", [](const cfgAxis_t &a) { return a.travel_min; });
    per_axis_f(s, "a.travel_max", [](const cfgAxis_t &a) { return a.travel_max; });
    per_axis_f(s, "a.radius", [](const cfgAxis_t &a) { return a.radius; });
    per_axis_f(s, "a.recip_velocity_max", [](const cfgAxis_t &a) { return a.recip_velocity_max; });
    per_axis_f(s, "a.recip_feedrate_max", [](const cfgAxis_t &a) { return a.recip_feedrate_max; });
    per_axis_f(s, "a.max_junction_accel", [](const cfgAxis_t &a) { return a.max_junction_accel; });
    per_axis_f(s, "a.high_junction_accel", [](const cfgAxis_t &a) { return a.high_junction_accel; });
    per_axis_i(s, "a.homing_input", [](const cfgAxis_t &a) { return a.homing_input; });
    per_axis_i(s, "a.homing_dir", [](const cfgAxis_t &a) { return a.homing_dir; });
    per_axis_f(s, "a.search_velocity", [](const cfgAxis_t &a) { return a.search_velocity; });
    per_axis_f(s, "a.latch_velocity", [](const cfgAxis_t &a) { return a.latch_velocity; });
    per_axis_f(s, "a.latch_backoff", [](const cfgAxis_t &a) { return a.latch_backoff; });
    per_axis_f(s, "a.zero_backoff", [](const cfgAxis_t &a) { return a.zero_backoff; });
    num(s, "default_coord_system", sm->default_coord_system);
    num(s, "default_select_plane", sm->default_select_plane);
    num(s, "default_units_mode", sm->default_units_mode);
    num(s, "default_path_control", sm->default_path_control);
    num(s, "default_distance_mode", sm->default_distance_mode);
}

void runtime(State &s) {
    num(s, "machine_state", sm->machine_state);
    num(s, "cycle_type", sm->cycle_type);
    num(s, "motion_state", sm->motion_state);
    num(s, "hold_type", sm->hold_type);
    num(s, "hold_exit", sm->hold_exit);
    num(s, "hold_state", sm->hold_state);
    num(s, "queue_flush_state", sm->queue_flush_state);
    num(s, "cycle_start_state", sm->cycle_start_state);
    num(s, "job_kill_state", sm->job_kill_state);
    num(s, "mfo_state", sm->mfo_state);
    ints(s, "return_flags", sm->return_flags, AXES);
    num(s, "limit_requested", sm->limit_requested);
    num(s, "deferred_write_flag", sm->deferred_write_flag);
    num(s, "homing_state", sm->homing_state);
    ints(s, "homed", sm->homed, AXES);
    num(s, "probe_report_enable", sm->probe_report_enable);
    ints(s, "probe_state", sm->probe_state, PROBES_STORED);
    num(s, "probe_input", sm->probe_input);
    matrix(s, "probe_results", sm->probe_results);
    matrix(s, "rotation_matrix", sm->rotation_matrix);
    flt(s, "rotation_z_offset", sm->rotation_z_offset);
    flt(s, "jogging_dest", sm->jogging_dest);
    // the active model: this machine's own gm, its own runtime's gm, or something else
    const mpPlannerRuntime_t *own_mr = (sm == &cm2) ? &mr2 : &mr1;
    const char *am = (sm->am == &sm->gm) ? "\"MODEL\"" : (sm->am == &own_mr->gm) ? "\"RUNTIME\"" : "\"other\"";
    s.emplace_back("am", am);
}

void models(State &s) {
    trace::Line gm;
    gm.gm(&sm->gm);
    s.emplace_back("gm", gm.str());
    const GCodeStateX_t &x = sm->gmx;
    num(s, "gmx.last_line_number", x.last_line_number);
    floats(s, "gmx.position", x.position, AXES);
    floats(s, "gmx.g92_offset", x.g92_offset, AXES);
    floats(s, "gmx.g28_position", x.g28_position, AXES);
    floats(s, "gmx.g30_position", x.g30_position, AXES);
    floats(s, "gmx.p1_position", x.p1_position, AXES);
    num(s, "gmx.m48_enable", x.m48_enable);
    num(s, "gmx.mfo_enable", x.mfo_enable);
    flt(s, "gmx.mfo_factor", x.mfo_factor);
    num(s, "gmx.mto_enable", x.mto_enable);
    flt(s, "gmx.mto_factor", x.mto_factor);
    num(s, "gmx.g92_offset_enable", x.g92_offset_enable);
    num(s, "gmx.block_delete_switch", x.block_delete_switch);
    matrix(s, "tt.tt_offset", tt.tt_offset);
}

void arc(State &s) {
    const cmArc_t &a = sm->arc;
    num(s, "arc.run_state", a.run_state);
    floats(s, "arc.position", a.position, AXES);
    floats(s, "arc.ijk_offset", a.ijk_offset, 3);
    flt(s, "arc.length", a.length);
    flt(s, "arc.radius", a.radius);
    flt(s, "arc.theta", a.theta);
    flt(s, "arc.angular_travel", a.angular_travel);
    flt(s, "arc.planar_travel", a.planar_travel);
    flt(s, "arc.linear_travel", a.linear_travel);
    num(s, "arc.full_circle", a.full_circle);
    flt(s, "arc.rotations", a.rotations);
    num(s, "arc.plane_axis_0", a.plane_axis_0);
    num(s, "arc.plane_axis_1", a.plane_axis_1);
    num(s, "arc.linear_axis", a.linear_axis);
    flt(s, "arc.segments", a.segments);
    num(s, "arc.segment_count", a.segment_count);
    flt(s, "arc.segment_theta", a.segment_theta);
    flt(s, "arc.segment_linear_travel", a.segment_linear_travel);
    flt(s, "arc.center_0", a.center_0);
    flt(s, "arc.center_1", a.center_1);
    trace::Line gm;
    gm.gm(&a.gm);
    s.emplace_back("arc.gm", gm.str());
}

}  // namespace

State state() {
    State s;
    s.reserve(110);
    trace::Line which;
    which.machine(cm);
    s.emplace_back("cm", which.str());
    State m = state_of(cm, "");
    s.insert(s.end(), m.begin(), m.end());
    return s;
}

State state_of(const cmMachine_t *machine, const char *prefix) {
    State s;
    s.reserve(110);
    sm = machine;
    config(s);
    runtime(s);
    models(s);
    arc(s);
    if (*prefix) {
        State out;
        for (auto &kv : s) {
            if (kv.first != "tt.tt_offset") { out.emplace_back(prefix + kv.first, kv.second); }  // tt is shared
        }
        return out;
    }
    return s;
}

bool real_mp_planner_is_full(const mpPlanner_t *mp) asm("__real__Z18mp_planner_is_fullPK9mpPlanner");

bool arc_callback_runs(const void *machine) {
    const cmMachine_t *m = (const cmMachine_t *)machine;
    return m->arc.run_state != BLOCK_INACTIVE && !real_mp_planner_is_full(mp);
}

namespace {

}  // namespace

std::string diff(const State &before, const State &now) {
    std::string d;
    for (size_t i = 0; i < now.size(); i++) {
        if (i < before.size() && before[i].second == now[i].second) { continue; }
        d += d.empty() ? "{" : ",";
        trace::put_string(d, now[i].first.c_str());
        d += ":" + now[i].second;
    }
    return d.empty() ? d : d + "}";
}

State Recorder::snapshot() const {
    State s = state();
    if (extra) {
        State e = extra();
        s.insert(s.end(), e.begin(), e.end());
    }
    return s;
}

void Recorder::begin_entry(const char *fn, const std::string &args) {
    State now = snapshot();
    std::string d = diff(last, now);
    group.clear();
    if (!d.empty()) { group += "{\"t\":\"sync\",\"d\":" + d + "}\n"; }
    group += "{\"t\":\"enter\",\"f\":\"";
    group += fn;
    group += "\",\"a\":[" + args + "]}\n";
    at_entry = now;
    depth++;
}

void Recorder::write(const std::string &text) {
    if (rle && text == previous) {
        repeats++;
        return;
    }
    close();
    fputs(text.c_str(), out);
    previous = text;
}

void Recorder::close() {
    if (out && repeats > 0) {
        fprintf(out, "{\"t\":\"repeat\",\"n\":%lu}\n", repeats);
        repeats = 0;
    }
    if (out) { fflush(out); }
}

void Recorder::end_entry(const std::string &ret) {
    depth--;
    State now = snapshot();
    std::string line = "{\"t\":\"exit\"";
    if (!ret.empty()) { line += ",\"r\":" + ret; }
    std::string d = diff(at_entry, now);
    if (!d.empty()) { line += ",\"d\":" + d; }
    group += line + "}\n";
    write(group);
    last = std::move(now);
}

void Recorder::begin_import() {
    before_import = snapshot();
    in_import = true;
}

void Recorder::end_import(const char *fn, const std::string &args, const std::string &ret) {
    in_import = false;
    std::string line = "{\"t\":\"call\",\"f\":\"";
    line += fn;
    line += "\",\"a\":[" + args + "]";
    if (!ret.empty()) { line += ",\"r\":" + ret; }
    std::string d = diff(before_import, snapshot());
    if (!d.empty()) { line += ",\"d\":" + d; }
    group += line + "}\n";
}

namespace {
Recorder recorder;  // the canonical-machine trace
}

void open(FILE *f) { recorder.open(f); }
bool entry_recording() { return recorder.entry_recording(); }
bool import_recording() { return recorder.import_recording(); }
void begin_entry(const char *fn, const std::string &args) { recorder.begin_entry(fn, args); }
void end_entry(const std::string &ret) { recorder.end_entry(ret); }
void begin_import() { recorder.begin_import(); }
void end_import(const char *fn, const std::string &args, const std::string &ret) { recorder.end_import(fn, args, ret); }

}  // namespace ctrace
