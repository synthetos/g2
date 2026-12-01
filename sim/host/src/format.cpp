// SPDX-License-Identifier: GPL-2.0-only
// Copyright (c) 2026 Riley Porter
/*
 * format.cpp - JSON primitives and symbol names for configuration exports and developer traces.
 */
#include "g2core.h"
#include "canonical_machine.h"
#include "gcode.h"
#include "planner.h"
#include "format.h"

#include <cmath>
#include <cstdio>
#include <cstring>
#include <map>
#include <unistd.h>
#include <sys/wait.h>
#include <cerrno>

void sim_periodic();  // main.cpp: a known function to locate the symbol table at run time

namespace {
FILE *open_symbols(bool sizes, pid_t &child) {
    char exe[4096];
    const ssize_t length = readlink("/proc/self/exe", exe, sizeof(exe) - 1);
    if (length < 0 || length == sizeof(exe) - 1) { return nullptr; }
    exe[length] = 0;
    int pipes[2];
    if (pipe(pipes) != 0) { return nullptr; }
    child = fork();
    if (child == 0) {
        close(pipes[0]);
        if (dup2(pipes[1], STDOUT_FILENO) < 0) { _exit(127); }
        close(pipes[1]);
        if (sizes) { execlp("nm", "nm", "-C", "-S", "--defined-only", "--", exe, (char *)nullptr); }
        else { execlp("nm", "nm", "-C", "--defined-only", "--", exe, (char *)nullptr); }
        _exit(127);
    }
    close(pipes[1]);
    if (child < 0) { close(pipes[0]); return nullptr; }
    FILE *stream = fdopen(pipes[0], "r");
    if (!stream) {
        close(pipes[0]);
        while (waitpid(child, nullptr, 0) < 0 && errno == EINTR) {}
    }
    return stream;
}
void close_symbols(FILE *stream, pid_t child) {
    fclose(stream);
    while (waitpid(child, nullptr, 0) < 0 && errno == EINTR) {}
}
}  // namespace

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

std::string function_name(const void *fn) {
    static std::map<uintptr_t, std::string> names;
    static bool loaded = false;
    if (!loaded) {
        loaded = true;
        std::map<uintptr_t, std::string> raw;
        uintptr_t anchor = 0;
        pid_t child;
        FILE *p = open_symbols(false, child);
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
        if (p) { close_symbols(p, child); }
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
        pid_t child;
        FILE *f = open_symbols(true, child);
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
        if (f) { close_symbols(f, child); }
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
