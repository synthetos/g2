#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
# Copyright (c) 2026 Riley Porter
"""Generate the seam-trace wrappers: one --wrap wrapper per symbol that any trace records.

    python3 scripts/gen_traces.py      # after `make`; rewrites host/src/trace_wraps.cpp and host/trace_wraps.mk

Roles, all read from the built objects so the wrappers follow g2core's code:
- parser call: the functions gcode_parser.o imports (parser trace, trace_parser.h);
- cm entry / cm import: canonical_machine.o and plan_arc.o functions other objects call, minus per-pass getters and nvObj_t
  config accessors / the functions it calls, minus libc and init plumbing (trace_cm.h);
- planner entry / planner import: the same for the planner/exec unit (planner.o, plan_line.o, plan_zoid.o,
  plan_exec.o, cycle_feedhold.o), minus pure getters / minus utility math outside the observed boundary (trace_planner.h).
A symbol with several roles gets one wrapper with a hook per role. Return types come from the g2core and host
headers; an unknown parameter type stops the generator rather than guessing.

Symbols with hand-written wrappers (upstream_fixes.cpp, spin_waits.cpp) are left out here; those wrappers call
the canonical-machine trace hooks themselves.
"""
import re
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
BUILD = ROOT / "build-traces"
HEADER_DIRS = [ROOT.parent / "g2core", ROOT / "host" / "include"]

CM_UNIT = ["canonical_machine.o", "plan_arc.o"]  # the arc state is part of cmMachine_t
CYCLES_UNIT = ["cycle_homing.o", "cycle_probing.o", "cycle_jogging.o"]
CYCLES_ENTRY_EXCLUDE = re.compile(r"^$")
PLANNER_UNIT = ["planner.o", "plan_line.o", "plan_zoid.o", "plan_exec.o",
                "cycle_feedhold.o"]  # feedhold writes planner and runtime state directly
PLANNER_ENTRY_EXCLUDE = re.compile(r"^(mp_get_|mp_planner_is_full$|mp_has_runnable_buffer$|mp_runtime_is_idle$|"
                                   r"mp_is_phat_city_time$|planner_assert$|_exec_json_command$|cm_has_hold$|cm_feedhold_command_blocker$)")
PLANNER_IMPORT_EXCLUDE = {"get_axis_vector_length"}  # utility math outside the observed boundary
HAND_WRAPPED = {"mp_queue_command", "mp_json_command", "mp_planner_is_full", "st_prep_line", "st_prep_dwell",
                "st_prep_command", "st_prep_out_of_band_dwell"}
NOT_CALLS = {"memcpy", "memset", "round", "strchr", "strcmp", "strcpy", "strlen", "strncmp", "sprintf", "sqrtf",
             "nv_copy_string", "planner_init"}
CM_ENTRY_EXCLUDE = re.compile(r"^(cm_get_|get\w+Config_1$|canonical_machine_inits$|"
                              r"canonical_machine_test_assertions$|cm_deferred_write_callback$)")
ENTRY_HOOKS = ["gcode_parser", "gc_run_gc"]  # hand-written in trace_parser.cpp


def nm(obj: str, *flags: str) -> list[str]:
    return subprocess.run(["nm", *flags, str(BUILD / obj)], capture_output=True, text=True, check=True).stdout.splitlines()


def demangle(names: list[str]) -> list[str]:
    out = subprocess.run(["c++filt"], input="\n".join(names), capture_output=True, text=True, check=True).stdout
    return out.splitlines()


def functions(mangled: list[str]) -> dict[str, tuple[str, list[str]]]:
    """mangled -> (name, [param types]) for the C++ functions among `mangled`."""
    out = {}
    for m, d in zip(mangled, demangle(mangled), strict=True):
        if "(" not in d or "::" in d.split("(", 1)[0]:
            continue  # data symbol, plain C function, or a C++ method
        name = d.split("(", 1)[0]
        out[m] = (name, split_params(d[d.index("(") + 1:d.rindex(")")]))
    return out


def split_params(params: str) -> list[str]:
    """Split on top-level commas (function-pointer types contain commas)."""
    if params in ("", "void"):
        return []
    parts, depth, cur = [], 0, ""
    for c in params:
        if c == "," and depth == 0:
            parts.append(cur.strip())
            cur = ""
            continue
        depth += c == "("
        depth -= c == ")"
        cur += c
    return parts + [cur.strip()]


def undefined(obj: str) -> list[str]:
    return [line.split()[-1] for line in nm(obj, "-u")]


def defined(obj: str) -> list[str]:
    return [line.split()[2] for line in nm(obj, "--defined-only") if len(line.split()) == 3 and line.split()[1] == "T"]


def unit_seam(objs: list[str], entry_exclude, import_exclude: set) -> tuple[dict, dict]:
    """(entries, imports) of a unit of objects: its functions others call, and the functions it calls."""
    defs, und = {}, {}
    for o in objs:
        defs.update(functions(defined(o)))
        und.update(functions(undefined(o)))
    others = set()
    for o in BUILD.glob("*.o"):
        if o.name not in objs:
            others |= set(undefined(o.name))
    no_nv = lambda f: not any("nvObject" in t for t in f[1])  # noqa: E731
    entries = {m: f for m, f in defs.items() if m in others and not entry_exclude.match(f[0]) and no_nv(f)}
    imports = {m: f for m, f in und.items()
               if m not in defs and no_nv(f) and f[0] not in NOT_CALLS and f[0] not in import_exclude}
    return entries, imports


def sets() -> tuple[dict, dict[str, set]]:
    """All wrapped functions, and the mangled names per role."""
    parser = functions(undefined("gcode_parser.o"))
    cm_e, cm_i = unit_seam(CM_UNIT, CM_ENTRY_EXCLUDE, set())
    pl_e, pl_i = unit_seam(PLANNER_UNIT, PLANNER_ENTRY_EXCLUDE, PLANNER_IMPORT_EXCLUDE)
    cy_e, cy_i = unit_seam(CYCLES_UNIT, CYCLES_ENTRY_EXCLUDE, PLANNER_IMPORT_EXCLUDE)
    roles = {"parser": set(parser), "cm_entry": set(cm_e), "cm_import": set(cm_i),
             "pl_entry": set(pl_e), "pl_import": set(pl_i), "cy_entry": set(cy_e), "cy_import": set(cy_i)}
    everything = {}
    for d in (parser, cm_e, cm_i, pl_e, pl_i, cy_e, cy_i):
        everything.update(d)
    everything = {m: f for m, f in everything.items() if f[0] not in HAND_WRAPPED and f[0] not in NOT_CALLS}
    return everything, roles


_headers = None


def return_type(name: str) -> str:
    """'void', 'float', 'ptr' or 'int' (stat_t, bool, enums, small integers), from the declaration."""
    global _headers
    if _headers is None:
        _headers = "\n".join(p.read_text(errors="replace") for d in HEADER_DIRS for p in sorted(d.glob("*.h")))
    m = re.search(r"^[ \t]*((?:[\w:]+[ \t*&]+)+?)\*?[ \t]*" + re.escape(name) + r"[ \t]*\(", _headers, re.M)
    if not m:
        raise SystemExit(f"gen_traces: no declaration found for {name}")
    prefix = re.sub(r"\b(static|inline|extern|const)\b", "", m.group(0).split(name)[0]).strip()
    if "*" in prefix:
        return "ptr"
    if prefix == "void":
        return "void"
    if prefix in ("float", "double"):
        return "float"
    return "int"


def c_type(t: str) -> str:
    return {"void (*)(float*, bool*)": "cm_exec_t"}.get(t, t)


def record(name: str, idx: int, t: str, var: str) -> str:
    if name == "kn_forward_kinematics":
        return "args.floats(a0, MOTORS);" if idx == 0 else 'args.s("out");'  # output: recorded as the return
    if t in ("float const*", "float*"):
        return f"args.floats({var}, {3 if (name == 'cm_arc_feed' and idx == 2) else 'AXES'});"
    if t in ("bool const*", "bool*"):
        return f"args.bools({var}, {3 if (name == 'cm_arc_feed' and idx == 3) else 'AXES'});"
    if t == "unsigned short&":
        return f"args.i((long){var});"
    if t in ("char*", "char const*"):
        return f"args.s({var});"
    if t in ("GCodeState_t*", "GCodeState_t const*"):
        return f"args.gm({var});" if name == "mp_aline" else f"args.model({var});"
    simple = {"cmMachine*": "machine", "mpPlanner const*": "planner", "mpPlanner*": "planner", "mpBuf_t*": "buffer",
              "mpPlannerRuntime*": "runtime", "ToolHead*": "pointer", "void (*)(float*, bool*)": "callback"}
    if t in simple:
        return f"args.{simple[t]}((const void *){var});"
    if t == "float":
        return f"args.f({var});"
    if t == "bool":
        return f"args.b({var});"
    if "*" not in t and "(" not in t:
        return f"args.i((long){var});"  # integers and enums
    raise SystemExit(f"gen_traces: no recorder for parameter type {t!r} of {name}")


RENDER = {"void": None, "float": "{ std::string x; trace::put_float(x, r); ret = x; }",
          "ptr": "ret = r ? \"\\\"ptr\\\"\" : \"null\";", "int": "ret = std::to_string((long)r);"}


# role -> (namespace, kind): kind "call" (parser trace) or "entry"/"import"
ROLES = {"parser": ("ptrace", "call"), "cm_entry": ("ctrace", "entry"), "cm_import": ("ctrace", "import"),
         "pl_entry": ("ltrace", "entry"), "pl_import": ("ltrace", "import"),
         "cy_entry": ("ytrace", "entry"), "cy_import": ("ytrace", "import")}


def wrapper(m: str, name: str, types: list[str], roles: list[str]) -> str:
    kind = return_type(name)
    rt = real_return(name)
    params = ", ".join(f"{c_type(t)} a{i}" for i, t in enumerate(types))
    args = ", ".join(f"a{i}" for i in range(len(types)))
    rec = "\n    ".join(record(name, i, t, f"a{i}") for i, t in enumerate(types)) or "// no arguments"
    flags, begins, ends = [], [], []
    for n, role in enumerate(roles):
        ns, k = ROLES[role]
        cond = {"call": f"{ns}::recording()", "entry": f"{ns}::entry_recording()",
                "import": f"{ns}::import_recording()"}[k]
        if role == "pl_entry" and name == "mp_planner_callback":
            cond += " && !skip"
        if role == "pl_entry" and name == "cm_operation_runner_callback":
            cond += " && !ltrace::operation_runner_idle()"  # nothing to run; not recorded
        if role == "cy_entry" and name == "cm_homing_cycle_callback":
            cond += " && !ytrace::homing_callback_idle()"
        if role == "cy_entry" and name == "cm_probing_cycle_callback":
            cond += " && !ytrace::probing_callback_idle()"
        if role == "cm_entry" and name == "cm_arc_callback":
            cond += " && ctrace::arc_callback_runs(a0)"  # idle passes return at once; not recorded
        flags.append(f"    const bool h{n} = {cond};")
        begins.append({"call": f"if (h{n}) {{ {ns}::begin_call(); }}",
                       "entry": f'if (h{n}) {{ {ns}::begin_entry("{name}", args.str()); }}',
                       "import": f"if (h{n}) {{ {ns}::begin_import(); }}"}[k])
        ends.insert(0, {"call": f'if (h{n}) {{ {ns}::end_call("{name}", args.str(), ret); }}',
                        "entry": f"if (h{n}) {{ {ns}::end_entry(ret); }}",
                        "import": f'if (h{n}) {{ {ns}::end_import("{name}", args.str(), ret); }}'}[k])
    any_h = " || ".join(f"h{n}" for n in range(len(roles)))
    pre = ""
    passthru = f"return real_{name}({args});"
    if name == "mp_planner_callback":  # skip (and check) the trivial early exits; see trace_planner.h
        pre = ("    const bool skip = ltrace::entry_recording() && ltrace::planner_callback_trivial();\n"
               "    const std::string fp = skip ? ltrace::planner_callback_fingerprint() : std::string();\n")
        passthru = (f"{rt} r = real_{name}({args});\n"
                    "        if (skip) { ltrace::check_skipped_callback(fp == ltrace::planner_callback_fingerprint()); }\n"
                    "        return r;")
    if kind == "void":
        call, render, back = f"real_{name}({args});", "", "return;"
    else:
        call, render, back = f"{rt} r = real_{name}({args});", RENDER[kind], "return r;"
    if name == "kn_forward_kinematics":  # the output array is the record's return value
        render = "{ trace::Line o; o.floats(a1, AXES); ret = o.str(); }"
    if name == "get_status_message":  # the text (homing error messages embed it)
        render = "{ std::string x; trace::put_string(x, r); ret = x; }"
    if name == "en_get_encoder_snapshot_vector":  # the snapshot's steps, not just a pointer
        render = "{ trace::Line o; o.floats(r, MOTORS); ret = o.str(); }"
    nl = "\n    "
    return f"""
{rt} real_{name}({params}) asm("__real_{m}");
{rt} wrap_{name}({params}) asm("__wrap_{m}");
{rt} wrap_{name}({params}) {{
{pre}{chr(10).join(flags)}
    if (!({any_h})) {{
        {passthru}
    }}
    trace::Line args;
    {rec}
    {nl.join(begins)}
    {call}
    std::string ret;
    {render}
    {nl.join(ends)}
    {back}
}}
"""


def real_return(name: str) -> str:
    """The C++ return type as declared (for the wrapper's signature)."""
    m = re.search(r"^[ \t]*((?:[\w:]+[ \t*&]+)+?)(\*?)[ \t]*" + re.escape(name) + r"[ \t]*\(", _headers, re.M)
    t = re.sub(r"\b(static|inline|extern)\b", "", m.group(1)).strip() + (" *" if m.group(2) else "")
    return re.sub(r"\s+", " ", t).strip()


HEAD = '''// SPDX-License-Identifier: GPL-2.0-only
// Copyright (c) 2026 Riley Porter
/*
 * trace_wraps.cpp - GENERATED by scripts/gen_traces.py; do not edit.
 * One --wrap wrapper per traced symbol, with hooks for each applicable trace role.
 * Roles: parser, canonical-machine, planner and cycle entry/import (see trace_*.h).
 */
#include "g2core.h"
#include "config.h"
#include "canonical_machine.h"
#include "gcode.h"
#include "spindle.h"
#include "coolant.h"
#include "json_parser.h"
#include "planner.h"
#include "plan_arc.h"
#include "report.h"
#include "stepper.h"
#include "temperature.h"
#include "hardware.h"
#include "trace_line.h"
#include "trace_parser.h"
#include "trace_cm.h"
#include "trace_planner.h"
#include "trace_cycles.h"
'''


def main() -> int:
    funcs, roles = sets()
    return_type("cm_dwell")  # load headers
    body = "".join(wrapper(m, n, t, [r for r in ROLES if m in roles[r]]) for m, (n, t) in sorted(funcs.items()))
    (ROOT / "host" / "src" / "trace_wraps.cpp").write_text("\n".join(line.rstrip() for line in (HEAD + body).splitlines()) + "\n")
    hooks = ["_Z12gcode_parserPc", "_Z9gc_run_gcP8nvObject"]
    mk = ("# SPDX-License-Identifier: GPL-2.0-only\n# Copyright (c) 2026 Riley Porter\n# GENERATED by scripts/gen_traces.py: symbols wrapped for the seam traces\nTRACE_WRAP := "
          + " \\\n    ".join(hooks + sorted(funcs)) + "\n")
    (ROOT / "host" / "trace_wraps.mk").write_text(mk)
    print(f"{len(funcs)} wrappers: " + ", ".join(f"{len(v)} {k}" for k, v in roles.items()))
    return 0


if __name__ == "__main__":
    sys.exit(main())
