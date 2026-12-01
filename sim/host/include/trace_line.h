// SPDX-License-Identifier: GPL-2.0-only
// Copyright (c) 2026 Riley Porter
/*
 * trace_line.h - shared pieces of the seam traces (parser trace, canonical-machine trace).
 *
 * Line renders call arguments as the inside of a JSON array, once, so every trace that records a call writes the
 * same text. Floats use 9 significant digits (round-trips a float exactly); NaN/inf are strings.
 */
#ifndef TRACE_LINE_H_ONCE
#define TRACE_LINE_H_ONCE

#include <cstdint>
#include <string>

struct GCodeState_t;

namespace trace {

void put_string(std::string &dst, const char *s);
void put_float(std::string &dst, float v);

/// The inside of a JSON array, built one value at a time.
class Line {
  public:
    void f(float v);
    void b(bool v);
    void i(long v);
    void s(const char *v);
    void floats(const float *v, int n);  // null -> null
    void bools(const bool *v, int n);
    void raw(const std::string &json);    // an already-rendered value
    void model(const void *gcode_state);  // "MODEL", "RUNTIME" or "other"
    void gm(const GCodeState_t *gs);      // the whole G-code state as an object
    void machine(const void *cm);         // "cm1", "cm2"
    void planner(const void *mp);         // "mp1", "mp2"
    void runtime(const void *mr);         // "mr1", "mr2"
    void callback(const void *fn);        // the function's name, from the symbol table
    void pointer(const void *p);          // "ptr" or null
    void buffer(const void *bf);          // a planner buffer: "mp1[i]", "mp2[i]"
    const std::string &str() const { return s_; }

  private:
    std::string s_;
    void sep();
};

/// Name of a function in this executable ("_exec_select_tool"), or "?" (reads the symbol table once).
std::string function_name(const void *fn);
/// The data symbol containing `p`, as "symbol" or "symbol+offset" (decimal), or "?" (from nm, like function_name).
std::string data_name(const void *p);

}  // namespace trace

#endif
