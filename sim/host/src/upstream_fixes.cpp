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
 * upstream_fixes.cpp - host-side mitigations for g2core bugs that the board hides but a PC would crash on.
 * g2core's source stays unmodified; each fix is a linker --wrap (see the Makefile) and is documented in
 * docs/simulator.md ("g2core findings").
 *
 * 1. Null command arguments. Eleven callers queue commands as mp_queue_command(fn, nullptr, nullptr)
 *    (spindle speed/direction, tool change, program end, feedhold, homing, probing). mp_queue_command copies
 *    AXES values from both pointers into the planner buffer. On the SAM S70, address 0 is flash (the vector
 *    table), so the firmware reads those bytes as values and carries on; the callbacks ignore them. On the
 *    host, address 0 is unmapped and the read segfaults. Substitute zeros for null arguments.
 *    mp_json_command (M100) makes the same call inside planner.cpp, out of --wrap's reach, so it is replaced
 *    below with the same three steps. Its callback _exec_json_command is static; the Makefile makes that
 *    symbol global in build/planner.o (objcopy --globalize-symbol), which changes no code.
 */
#include "g2core.h"
#include "planner.h"
#ifdef G2_SIM_TRACES
#include "trace_cm.h"
#include "trace_cycles.h"
#include "trace_planner.h"
#include "trace_line.h"
#endif
#include "xio.h"  // RX_BUFFER_SIZE

#include <cstddef>
#include <cstring>

void real_mp_queue_command(cm_exec_t, float *, bool *) asm("__real__Z16mp_queue_commandPFvPfPbES_S0_");

void wrap_mp_queue_command(cm_exec_t cm_exec, float *value, bool *flag) asm("__wrap__Z16mp_queue_commandPFvPfPbES_S0_");

#ifdef G2_SIM_TRACES
namespace {
/// Record a queued command's arrays: only what the caller set (the rest of the six-entry arrays is
/// uninitialized stack). _exec_select_tool: one value; _exec_coolant_control: one value, two flags (mist,
/// flood); _exec_absolute_origin (G28.3): the flagged axes; others: as given.
void render_queued(trace::Line &args, cm_exec_t cm_exec, const float *value, const bool *flag) {
    args.callback((const void *)cm_exec);
    const std::string name = trace::function_name((const void *)cm_exec);
    if (name == "_exec_select_tool") {
        args.floats(value, 1);
    } else if (name == "_exec_coolant_control") {
        args.floats(value, 1);
        args.bools(flag, 2);
        return;
    } else if (value && flag) {
        std::string v = "[";
        for (int i = 0; i < AXES; i++) {
            v += i ? "," : "";
            if (flag[i]) { trace::put_float(v, value[i]); } else { v += "null"; }
        }
        args.raw(v + "]");
    } else {
        args.floats(value, AXES);
    }
    args.bools(flag, AXES);
}

// The planner calls queued callbacks through bf->cm_func, out of --wrap's reach. Each queued callback is
// replaced by this trampoline, which records the call in the planner trace (a pseudo-call "cm_exec", with the
// state it changes) and runs the real one. The real callback is found from the buffer, by its address.
cm_exec_t real_callback[PLANNER_QUEUE_SIZE + SECONDARY_QUEUE_SIZE];

int buffer_index(const mpBuf_t *bf) {
    if (bf >= mp1_queue && bf < mp1_queue + PLANNER_QUEUE_SIZE) { return (int)(bf - mp1_queue); }
    if (bf >= mp2_queue && bf < mp2_queue + SECONDARY_QUEUE_SIZE) {
        return PLANNER_QUEUE_SIZE + (int)(bf - mp2_queue);
    }
    return -1;
}

void traced_callback(float *value, bool *flag) {
    const mpBuf_t *bf = (const mpBuf_t *)((const char *)value - offsetof(mpBuf_t, unit));
    const int i = buffer_index(bf);
    cm_exec_t real = i >= 0 ? real_callback[i] : nullptr;
    if (!real) { return; }
    // feedhold's own callbacks (_feedhold_*_done_callback) are part of the planner unit: run, not recorded
    const bool pi = ltrace::import_recording() && trace::function_name((const void *)real).rfind("_feedhold_", 0) != 0;
    trace::Line args;
    if (pi) {
        render_queued(args, real, value, flag);
        ltrace::begin_import();
    }
    const std::string name = trace::function_name((const void *)real);
    const bool ye = ytrace::entry_recording() && ytrace::is_cycle_callback(name);
    if (ye) {
        trace::Line a;
        a.s(name.c_str());
        ytrace::begin_entry("cm_exec", a.str());
    }
    real(value, flag);
    if (ye) { ytrace::end_entry(""); }
    if (pi) { ltrace::end_import("cm_exec", args.str(), ""); }
}
}  // namespace
#endif

void wrap_mp_queue_command(cm_exec_t cm_exec, float *value, bool *flag) {
    static float zero_values[AXES] = {};
    static bool zero_flags[AXES] = {};
#ifdef G2_SIM_TRACES
    const bool ci = ctrace::import_recording();
    const bool pe = ltrace::entry_recording();
    const bool yi = ytrace::import_recording();  // homing and probing queue their motion-end callbacks
    trace::Line args;
    if (ci || pe || yi) { render_queued(args, cm_exec, value, flag); }
    if (pe) { ltrace::begin_entry("mp_queue_command", args.str()); }
    if (ci) { ctrace::begin_import(); }
    if (yi) { ytrace::begin_import(); }
    const int i = buffer_index(mp->q.w);  // the buffer mp_queue_command is about to fill
    if (i >= 0) { real_callback[i] = cm_exec; }
    real_mp_queue_command(i >= 0 ? traced_callback : cm_exec, value ? value : zero_values, flag ? flag : zero_flags);
    if (yi) { ytrace::end_import("mp_queue_command", args.str(), ""); }
    if (ci) { ctrace::end_import("mp_queue_command", args.str(), ""); }
    if (pe) { ltrace::end_entry(""); }
#else
    real_mp_queue_command(cm_exec, value ? value : zero_values, flag ? flag : zero_flags);
#endif
}

// --- mp_json_command (planner.cpp), with the null arguments fixed as above ---

// planner.cpp's JSON command queue, copied verbatim (an identical definition, so it names the same type as `jc`).
#define JSON_COMMAND_BUFFER_SIZE 3  // as planner.cpp
struct json_command_buffer_t {
    char buf[RX_BUFFER_SIZE];
    json_command_buffer_t *pv;
    json_command_buffer_t *nx;
};
struct _json_commands_t {
    json_command_buffer_t _json_bf[JSON_COMMAND_BUFFER_SIZE];
    json_command_buffer_t *_json_r;
    json_command_buffer_t *_json_w;
    int8_t available;
    void write_buffer(char *new_json) {
        strcpy(_json_w->buf, new_json);
        available--;
        _json_w = _json_w->nx;
    };
};
extern _json_commands_t jc;

void exec_json_command(float *value, bool *flag) asm("_ZL18_exec_json_commandPfPb");  // globalized, see above

stat_t wrap_mp_json_command(char *json_string) asm("__wrap__Z15mp_json_commandPc");
stat_t wrap_mp_json_command(char *json_string) {
#ifdef G2_SIM_TRACES
    const bool ci = ctrace::import_recording();
    const bool pe = ltrace::entry_recording();
    trace::Line args;
    args.s(json_string);
    if (pe) { ltrace::begin_entry("mp_json_command", args.str()); }
    if (ci) { ctrace::begin_import(); }
#endif
    jc.write_buffer(json_string);                    // as planner.cpp
    wrap_mp_queue_command(exec_json_command, nullptr, nullptr);
#ifdef G2_SIM_TRACES
    if (ci) { ctrace::end_import("mp_json_command", args.str(), "0"); }
    if (pe) { ltrace::end_entry("0"); }
#endif
    return STAT_OK;
}
