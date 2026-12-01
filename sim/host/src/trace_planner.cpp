// Adapted portions retain their original copyright and component-license notice below.
/*
 * planner.cpp - Cartesian trajectory planning and motion execution
 * This file is part of the g2core project
 *
 * Copyright (c) 2010 - 2019 Alden S. Hart, Jr.
 * Copyright (c) 2012 - 2019 Rob Giseburt
 *
 * This file ("the software") is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License, version 2 as published by the
 * Free Software Foundation. You should have received a copy of the GNU General Public
 * License, version 2 along with the software.  If not, see <http://www.gnu.org/licenses/>.
 *
 * As a special exception, you may use this file as part of a software library without
 * restriction. Specifically, if other files instantiate templates or use macros or
 * inline functions from this file, or you compile this file and link it with  other
 * files to produce an executable, this file does not by itself cause the resulting
 * executable to be covered by the GNU General Public License. This exception does not
 * however invalidate any other reasons why the executable file might be covered by the
 * GNU General Public License.
 *
 * THE SOFTWARE IS DISTRIBUTED IN THE HOPE THAT IT WILL BE USEFUL, BUT WITHOUT ANY
 * WARRANTY OF ANY KIND, EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES
 * OF MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT
 * SHALL THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 * LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM, OUT OF
 * OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE SOFTWARE.
 */
// New adaptation work:
// Copyright (c) 2026 Riley Porter


/*
 * trace_planner.cpp - the planner trace (see trace_planner.h).
 */
#include "g2core.h"
#include "canonical_machine.h"
#include "kinematics_cartesian.h"
#include "planner.h"
#include "recorder.h"
#include "trace_cm.h"
#include "trace_line.h"
#include "trace_planner.h"

extern CartesianKinematics<AXES, MOTORS> cartesian_kinematics;
extern bool sim_in_irq;  // main.cpp

#include <cstring>
#include <deque>

// cycle_feedhold.cpp's operation runner `op`: its types are local to that file, so they are mirrored here
// (same layout, read only) for the idle test.
struct OpAction {
    uint8_t number;
    OpAction *nx;
    stat_t (*func)();
};
struct OpRunner {
    OpAction action[6];
    OpAction *add;
    OpAction *run;
    bool in_operation;
};
extern OpRunner op;

namespace ltrace {
namespace {
FILE *out = nullptr;
int entry_depth = 0;
bool in_import = false;
// Shared state with version numbers: rendering it as text is slow and it rarely changes, so a byte snapshot is
// compared first and the text is re-rendered only when the bytes differ (the text decides what changed).
ctrace::State last, before_import;
uint64_t last_v = 0, at_entry_v = 0, before_import_v = 0;

// ---- entries made from inside a recorded call out (feedhold -> canonical machine -> mp_aline) ----
// They are recorded inside the call's record ("n": [...]), with their own calls out, so a replay can run them.
bool nested = false;              // inside such an entry
std::string nested_text;          // the current call's nested records, comma separated
std::string nested_cur;           // records of the nested entry being recorded
ctrace::State nested_base;        // state as of the last nested record of this call
ctrace::State nested_at_entry;    // state when the nested entry began
ctrace::State outer_before;       // the enclosing call's before-state, restored after the nested entry
uint64_t outer_before_v = 0;
bool nested_base_valid = false;

// ---- run-length encoding of repeated entry groups ----
std::string group;          // the current group's lines
uint64_t group_tick = 0;    // its enter tick
uint64_t prev_tick = 0;     // the previous group's enter tick
std::deque<std::string> history;  // keys of the last written groups (newest last)
std::vector<std::string> block;   // the repeating block, while a run is active
size_t run_pos = 0;
uint64_t run_n = 0;

/// Text of a group without its tick, plus the tick distance from the previous group.
std::string key(const std::string &text, uint64_t dk) {
    std::string t = text;
    const std::string tag = "\"k\":";
    size_t a = t.find(tag);
    if (a != std::string::npos) {
        size_t b = t.find(',', a);
        t.erase(a, b - a + 1);
    }
    return std::to_string((unsigned long long)dk) + "|" + t;
}

void flush_run() {
    if (!block.empty() && run_n > 0) {
        fprintf(out, "{\"t\":\"repeat\",\"p\":%zu,\"n\":%llu}\n", block.size(), (unsigned long long)run_n);
    }
    block.clear();
    run_pos = 0;
    run_n = 0;
}

void submit() {
    const std::string k = key(group, group_tick - prev_tick);
    prev_tick = group_tick;
    if (!block.empty()) {
        if (k == block[run_pos % block.size()]) {
            run_pos++;
            run_n++;
            group.clear();
            return;
        }
        flush_run();
        history.clear();  // a new pattern must be seen in full before it is encoded
    }
    fputs(group.c_str(), out);
    group.clear();
    history.push_back(k);
    if (history.size() > 4) { history.pop_front(); }
    const size_t n = history.size();
    if (n >= 2 && history[n - 1] == history[n - 2]) {
        block = {history[n - 1]};
    } else if (n >= 4 && history[n - 1] == history[n - 3] && history[n - 2] == history[n - 4]) {
        block = {history[n - 2], history[n - 1]};
    }
}

void floats(ctrace::State &s, const char *k, const float *v, int n) {
    trace::Line l;
    l.floats(v, n);
    s.emplace_back(k, l.str());
}

/// Both canonical machines (cm1 plain, cm2 as "cm2:..."), which is active, kinematics, active planner.
ctrace::State render() {
    ctrace::State s;
    trace::Line which;
    which.machine(cm);
    s.emplace_back("cm", which.str());
    ctrace::State m1 = ctrace::state_of(&cm1, ""), m2 = ctrace::state_of(&cm2, "cm2:");
    s.insert(s.end(), m1.begin(), m1.end());
    s.insert(s.end(), m2.begin(), m2.end());
    const auto &k = cartesian_kinematics;
    floats(s, "kn.steps_per_unit", k.steps_per_unit, MOTORS);
    floats(s, "kn.motor_offset", k.motor_offset, MOTORS);
    floats(s, "kn.joint_position", k.joint_position, AXES);
    floats(s, "kn.last_known_steps", k.last_known_steps, MOTORS);
    std::string map = "[", hold = "[";
    for (int m = 0; m < MOTORS; m++) {
        map += (m ? "," : "") + std::to_string(k.motor_map[m]);
        hold += (m ? "," : "") + std::to_string((int)k.hold_motor[m]);
    }
    s.emplace_back("kn.motor_map", map + "]");
    s.emplace_back("kn.hold_motor", hold + "]");
    s.emplace_back("kn.needs_sync_encoders", std::to_string((int)k.needs_sync_encoders));
    trace::Line p;
    p.planner(mp);
    s.emplace_back("mp", p.str());
    return s;
}

struct Raw {
    cmMachine_t machine;
    cmMachine_t machine2;
    cmToolTable_t tools;
    unsigned char kinematics[sizeof(cartesian_kinematics)];
    const void *active_cm;
    const void *active_mp;
};
Raw raw_now() {
    Raw r;
    memcpy(&r.machine, &cm1, sizeof(r.machine));
    memcpy(&r.machine2, &cm2, sizeof(r.machine2));
    memcpy(&r.tools, &tt, sizeof(r.tools));
    memcpy(r.kinematics, (const void *)&cartesian_kinematics, sizeof(r.kinematics));
    r.active_cm = cm;
    r.active_mp = mp;
    return r;
}

/// The current state and its version (a new version only when the rendered text changed).
const ctrace::State &state(uint64_t &version) {
    static Raw raw;
    static ctrace::State text;
    static uint64_t v = 0;
    static bool valid = false;
    Raw now = raw_now();
    if (!valid || memcmp(&now, &raw, sizeof(Raw)) != 0) {
        raw = now;
        ctrace::State fresh = render();
        if (!valid || fresh != text) {
            text = std::move(fresh);
            v++;
        }
        valid = true;
    }
    version = v;
    return text;
}
}  // namespace

bool operation_runner_idle() {
    return cm1.job_kill_state != JOB_KILL_REQUESTED && cm1.queue_flush_state != QUEUE_FLUSH_REQUESTED &&
           cm1.cycle_start_state != CYCLE_START_REQUESTED && op.run->func == nullptr;
}

void open(FILE *f) { out = f; }

void note(const char *kind) {
    if (!out) { return; }
    const std::string k = std::to_string((unsigned long long)rec::tick);
    std::string line;
    if (!strcmp(kind, "busy0") || !strcmp(kind, "busy1")) {
        line = std::string("{\"t\":\"busy\",\"k\":") + k + ",\"v\":" + (kind[4] == '1' ? "1" : "0") + "}\n";
    } else {
        line = std::string("{\"t\":\"") + kind + "\",\"k\":" + k + "}\n";
    }
    if (nested) {
        nested_cur += "," + line.substr(0, line.size() - 1);
    } else if (entry_depth > 0) {
        group += line;
    } else {
        flush_run();
        fputs(line.c_str(), out);
    }
}

void close() {
    if (out) {
        flush_run();
        fflush(out);
    }
}

bool entry_recording() {
    return out && ((entry_depth == 0 && !in_import) || (entry_depth == 1 && in_import && !nested));
}
bool import_recording() { return out && !in_import && (entry_depth == 1 || (nested && entry_depth == 2)); }

namespace {
void begin_nested(const char *fn, const std::string &args) {
    uint64_t v;
    const ctrace::State &now = state(v);
    if (!nested_base_valid) {
        nested_base = before_import;
        nested_base_valid = true;
    }
    const std::string d = ctrace::diff(nested_base, now);
    nested_cur.clear();
    if (!d.empty()) { nested_cur += "{\"t\":\"sync\",\"d\":" + d + "}"; }
    nested_cur += nested_cur.empty() ? "" : ",";
    nested_cur += "{\"t\":\"enter\",\"k\":" + std::to_string((unsigned long long)rec::tick) + ",\"f\":\"";
    nested_cur += fn;
    nested_cur += "\",\"a\":[" + args + "]}";
    nested_at_entry = now;
    outer_before = before_import;
    outer_before_v = before_import_v;
    nested = true;
    in_import = false;
    entry_depth = 2;
}

void end_nested(const std::string &ret) {
    entry_depth = 1;
    uint64_t v;
    const ctrace::State &now = state(v);
    std::string line = ",{\"t\":\"exit\"";
    if (!ret.empty()) { line += ",\"r\":" + ret; }
    const std::string d = ctrace::diff(nested_at_entry, now);
    if (!d.empty()) { line += ",\"d\":" + d; }
    nested_cur += line + "}";
    nested_text += (nested_text.empty() ? "" : ",") + nested_cur;
    nested_base = now;
    before_import = outer_before;
    before_import_v = outer_before_v;
    nested = false;
    in_import = true;
}
}  // namespace

void begin_entry(const char *fn, const std::string &args) {
    if (entry_depth == 1 && in_import) {
        begin_nested(fn, args);
        return;
    }
    uint64_t v;
    const ctrace::State &now = state(v);
    std::string d;
    if (v != last_v) {
        d = ctrace::diff(last, now);
        last = now;
        last_v = v;
    }
    group.clear();
    if (!d.empty()) { group += "{\"t\":\"sync\",\"d\":" + d + "}\n"; }
    group_tick = rec::tick;
    group += "{\"t\":\"enter\",\"k\":" + std::to_string((unsigned long long)rec::tick);
    if (sim_in_irq) { group += ",\"irq\":1"; }
    group += ",\"f\":\"";
    group += fn;
    group += "\",\"a\":[" + args + "]}\n";
    at_entry_v = v;  // == last_v; `last` holds the state at entry
    entry_depth++;
}

void end_entry(const std::string &ret) {
    if (nested && entry_depth == 2) {
        end_nested(ret);
        return;
    }
    entry_depth--;
    uint64_t v;
    const ctrace::State &now = state(v);
    std::string line = "{\"t\":\"exit\"";
    if (!ret.empty()) { line += ",\"r\":" + ret; }
    if (v != at_entry_v) {
        line += ",\"d\":" + ctrace::diff(last, now);
        last = now;
        last_v = v;
    }
    group += line + "}\n";
    submit();
}

void begin_import() {
    uint64_t v;
    const ctrace::State &now = state(v);
    if (v != before_import_v) {
        before_import = now;
        before_import_v = v;
    }
    in_import = true;
    if (!nested) {
        nested_text.clear();
        nested_base_valid = false;
    }
}

void end_import(const char *fn, const std::string &args, const std::string &ret) {
    in_import = false;
    std::string line = "{\"t\":\"call\",\"f\":\"";
    line += fn;
    line += "\",\"a\":[" + args + "]";
    if (!ret.empty()) { line += ",\"r\":" + ret; }
    uint64_t v;
    const ctrace::State &now = state(v);
    if (v != before_import_v) { line += ",\"d\":" + ctrace::diff(before_import, now); }
    if (nested) {  // a call out of a nested entry
        nested_cur += "," + line + "}";
        return;
    }
    if (!nested_text.empty()) {
        line += ",\"n\":[" + nested_text + "]";
        nested_text.clear();
    }
    group += line + "}\n";
}

// mp_planner_callback()'s early exits, as in planner.cpp:
//   queue empty, motion stopped, no hold                  -> planner_state = IDLE, return
//   no planning request and the block timeout not past    -> return
bool planner_callback_trivial() {
    const bool empty = mp->q.buffers_available == mp->q.queue_size;
    if (empty && cm->hold_state == FEEDHOLD_SYNC) { return false; }  // changes hold_state
    if (empty && cm->motion_state == MOTION_STOP && cm->hold_state == FEEDHOLD_OFF) {
        return mp->planner_state == PLANNER_IDLE;  // already idle: no change
    }
    return !mp->request_planning && !mp->block_timeout.isPast();
}

std::string planner_callback_fingerprint() {
    char buf[160];
    snprintf(buf, sizeof(buf), "%d %d %p %d %d", (int)mp->planner_state, (int)mp->request_planning, (void *)mp->p,
             (int)cm->hold_state, (int)mp->block_timeout.isSet());
    return buf;
}

void check_skipped_callback(bool unchanged) {
    if (out && !unchanged) {
        flush_run();
        fprintf(out, "{\"t\":\"warn\",\"k\":%llu,\"m\":\"skipped mp_planner_callback changed state\"}\n",
                (unsigned long long)rec::tick);
    }
}

}  // namespace ltrace
