// SPDX-License-Identifier: GPL-2.0-only
// Copyright (c) 2026 Riley Porter
/*
 * trace_parser.h - the parser trace (--trace-parser FILE): what gcode_parser.cpp asks of the rest of g2core.
 *
 * One JSON object per line:
 *   {"t":"line","s":"<block as received>","frm":<cm->gm.feed_rate_mode>}   a block enters the parser
 *   {"t":"call","f":"<function>","a":[<args>],"r":<return>}               a call the parser made
 *   {"t":"set","f":"gm.motion_mode","v":<value>}                           the parser wrote cm->gm.motion_mode
 *   {"t":"ret","r":<status>}                                               the parser returned
 *
 * Only calls made directly by gcode_parser.cpp are recorded (not what those calls do in turn). Arrays are AXES
 * long (IJK: 3). A GCodeState_t argument is "MODEL" when it is cm->gm. The wrappers that call begin_call/end_call are generated (gen_traces.py).
 */
#ifndef TRACE_PARSER_H_ONCE
#define TRACE_PARSER_H_ONCE

#include <cstdio>
#include <string>

namespace ptrace {

/// Start writing the trace to `f` (nullptr: tracing off).
void open(FILE *f);

/// True when a call should be recorded: inside the parser, and not inside another recorded call.
bool recording();

/// Around one recorded call: `args` is the rendered argument list, `ret` the rendered return value ("" = void).
void begin_call();
void end_call(const char *fn, const std::string &args, const std::string &ret);

}  // namespace ptrace

#endif
