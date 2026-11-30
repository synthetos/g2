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

void put_string(std::string &dst, const char *s) {
    dst += '"';
    for (const unsigned char *p = (const unsigned char *)s; *p; p++) {
        char buf[8];
        switch (*p) {
            case '"': dst += "\\\""; break;
            case '\\': dst += "\\\\"; break;
            case '\n': dst += "\\n"; break;
            case '\r': dst += "\\r"; break;
            case '\t': dst += "\\t"; break;
            default:
                if (*p < 0x20 || *p >= 0x7f) {
                    snprintf(buf, sizeof(buf), "\\u%04x", *p);
                    dst += buf;
                } else {
                    dst += (char)*p;
                }
        }
    }
    dst += '"';
}

void put_float(std::string &dst, float v) {
    char buf[32];
    if (std::isnan(v)) {
        dst += "\"nan\"";
    } else if (std::isinf(v)) {
        dst += v > 0 ? "\"inf\"" : "\"-inf\"";
    } else {
        snprintf(buf, sizeof(buf), "%.9g", (double)v);
        dst += buf;
    }
}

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

std::string function_name(const void *fn) {
    static std::map<uintptr_t, std::string> names;
    static bool loaded = false;
    if (!loaded) {
        loaded = true;
        std::map<uintptr_t, std::string> raw;
        uintptr_t anchor = 0;
        // resolve the path here: inside popen's shell, /proc/self would be nm itself
        char exe[512] = {};
        if (readlink("/proc/self/exe", exe, sizeof(exe) - 1) < 0) { return "?"; }
        std::string cmd = std::string("nm -C --defined-only '") + exe + "'";
        FILE *p = popen(cmd.c_str(), "r");
        char line[1024];
        while (p && fgets(line, sizeof(line), p)) {
            unsigned long addr;
            char type;
            char name[900];
            if (sscanf(line, "%lx %c %899[^\n]", &addr, &type, name) != 3) { continue; }
            if (type != 't' && type != 'T') { continue; }
            std::string n(name);
            if (n == "sim_periodic()") { anchor = addr; }
            raw[addr] = n.substr(0, n.find('('));
        }
        if (p) { pclose(p); }
        const uintptr_t slide = (uintptr_t)(void *)&sim_periodic - anchor;
        for (auto &kv : raw) { names[kv.first + slide] = kv.second; }
    }
    auto it = names.find((uintptr_t)fn);
    return it == names.end() ? "?" : it->second;
}

std::string data_name(const void *p) {
    struct Sym {
        uintptr_t size;
        std::string name;
    };
    static std::map<uintptr_t, Sym> syms;  // start address -> symbol
    static bool loaded = false;
    if (!loaded) {
        loaded = true;
        std::map<uintptr_t, Sym> raw;
        uintptr_t anchor = 0;
        char exe[512] = {};
        if (readlink("/proc/self/exe", exe, sizeof(exe) - 1) < 0) { return "?"; }
        std::string cmd = std::string("nm -C -S --defined-only '") + exe + "'";
        FILE *f = popen(cmd.c_str(), "r");
        char line[1024];
        while (f && fgets(line, sizeof(line), f)) {
            unsigned long addr, size;
            char type;
            char name[900];
            if (sscanf(line, "%lx %lx %c %899[^\n]", &addr, &size, &type, name) != 4) { continue; }
            if (!strchr("bBdDrRgGsS", type)) { continue; }
            if (!strcmp(name, "cm1")) { anchor = addr; }
            raw[addr] = {size, name};
        }
        if (f) { pclose(f); }
        const uintptr_t slide = (uintptr_t)(void *)&cm1 - anchor;
        for (auto &kv : raw) { syms[kv.first + slide] = kv.second; }
    }
    if (!p) { return "null"; }
    auto it = syms.upper_bound((uintptr_t)p);
    if (it == syms.begin()) { return "?"; }
    --it;
    const uintptr_t off = (uintptr_t)p - it->first;
    if (off >= it->second.size) { return "?"; }
    return off ? it->second.name + "+" + std::to_string(off) : it->second.name;
}

}  // namespace trace
