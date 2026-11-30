// SPDX-License-Identifier: GPL-2.0-only
/*
 * trace_line.cpp - argument rendering shared by the seam traces (see trace_line.h).
 */
#include "g2core.h"
#include "canonical_machine.h"
#include "gcode.h"
#include "planner.h"
#include "trace_line.h"

#include <cmath>
#include <cstdio>
#include <cstring>
#include <map>
#include <unistd.h>

void sim_periodic();  // main.cpp: a known function to locate the symbol table at run time

namespace trace {

void Line::sep() {
    if (!s_.empty()) { s_ += ','; }
}
void Line::f(float v) { sep(); put_float(s_, v); }
void Line::b(bool v) { sep(); s_ += v ? "true" : "false"; }
void Line::i(long v) { sep(); s_ += std::to_string(v); }
void Line::s(const char *v) { sep(); put_string(s_, v ? v : ""); }
void Line::raw(const std::string &json) { sep(); s_ += json; }
void Line::floats(const float *v, int n) {
    sep();
    if (!v) { s_ += "null"; return; }
    s_ += '[';
    for (int k = 0; k < n; k++) {
        if (k) { s_ += ','; }
        put_float(s_, v[k]);
    }
    s_ += ']';
}
void Line::bools(const bool *v, int n) {
    sep();
    if (!v) { s_ += "null"; return; }
    s_ += '[';
    for (int k = 0; k < n; k++) { s_ += (k ? "," : ""); s_ += v[k] ? "true" : "false"; }
    s_ += ']';
}
void Line::model(const void *gs) {
    sep();
    s_ += (gs == (const void *)&cm->gm) ? "\"MODEL\"" : (gs == (const void *)&mr->gm) ? "\"RUNTIME\"" : "\"other\"";
}
void Line::machine(const void *p) { sep(); s_ += p == &cm1 ? "\"cm1\"" : p == &cm2 ? "\"cm2\"" : "\"other\""; }
void Line::planner(const void *p) { sep(); s_ += p == &mp1 ? "\"mp1\"" : p == &mp2 ? "\"mp2\"" : "\"other\""; }
void Line::runtime(const void *p) { sep(); s_ += p == &mr1 ? "\"mr1\"" : p == &mr2 ? "\"mr2\"" : "\"other\""; }
void Line::pointer(const void *p) { sep(); s_ += p ? "\"ptr\"" : "null"; }
void Line::buffer(const void *p) {
    sep();
    const mpBuf_t *b = (const mpBuf_t *)p;
    if (b >= mp1_queue && b < mp1_queue + PLANNER_QUEUE_SIZE) {
        s_ += "\"mp1[" + std::to_string(b - mp1_queue) + "]\"";
    } else if (b >= mp2_queue && b < mp2_queue + SECONDARY_QUEUE_SIZE) {
        s_ += "\"mp2[" + std::to_string(b - mp2_queue) + "]\"";
    } else {
        s_ += p ? "\"other\"" : "null";
    }
}
void Line::callback(const void *fn) { sep(); put_string(s_, function_name(fn).c_str()); }

void Line::gm(const GCodeState_t *g) {
    std::string obj = "{";
    auto key = [&](const char *k) { obj += (obj.size() > 1 ? ",\"" : "\""); obj += k; obj += "\":"; };
    auto num = [&](const char *k, long v) { key(k); obj += std::to_string(v); };
    auto flt = [&](const char *k, float v) { key(k); put_float(obj, v); };
    auto arr = [&](const char *k, const float *v) { Line a; a.floats(v, AXES); key(k); obj += a.str(); };
    num("linenum", g->linenum);
    num("motion_mode", g->motion_mode);
    arr("target", g->target);
    arr("target_comp", g->target_comp);
    arr("display_offset", g->display_offset);
    flt("feed_rate", g->feed_rate);
    flt("P_word", g->P_word);
    num("feed_rate_mode", g->feed_rate_mode);
    num("select_plane", g->select_plane);
    num("units_mode", g->units_mode);
    num("path_control", g->path_control);
    num("distance_mode", g->distance_mode);
    num("arc_distance_mode", g->arc_distance_mode);
    num("absolute_override", g->absolute_override);
    num("coord_system", g->coord_system);
    num("motion_profile", g->motion_profile);
    num("tool", g->tool);
    num("tool_select", g->tool_select);
    flt("spindle_speed", g->spindle_speed);
    num("spindle_direction", g->spindle_direction);
    obj += "}";
    raw(obj);
}

}  // namespace trace
