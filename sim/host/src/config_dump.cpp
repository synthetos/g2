// SPDX-License-Identifier: GPL-2.0-only
// Copyright (c) 2026 Riley Porter
/*
 * config_dump.cpp - --dump-config FILE: g2core's configuration table (cfgArray) as built, one JSON line per row.
 *
 *   {"i":12,"g":"x","t":"xvm","f":95,"p":0,"print":"cm_print_vm","get":"cm_get_vm","set":"cm_set_vm",
 *    "target":"cm1+1234","def":1000,"kind":"single"}
 *
 * i: index; g: group; t: token (as stored: with the group prefix); f: flags (value type in the low bits, then
 * F_INITIALIZE 0x08, F_PERSIST 0x10, F_NOSTRIP 0x20, F_CONVERT 0x40, F_ICONVERT 0x80); p: display precision;
 * print/get/set: the handler functions' names; target: the variable the row reads and writes (symbol+offset);
 * def: the default value, macros expanded; kind: single, group or uber (group of groups).
 *
 * --dump-status FILE: get_status_message() for every status code, {"st":157,"msg":"..."} per line.
 */
#include "g2core.h"
#include "config.h"
#include "format.h"

#include <string>

void sim_dump_config(FILE *f) {
    for (index_t i = 0; i < nv_index_max(); i++) {
        const cfgItem_t &c = cfgArray[i];
        std::string l = "{\"i\":" + std::to_string((unsigned long)i) + ",\"g\":";
        trace::put_string(l, c.group ? c.group : "");
        l += ",\"t\":";
        trace::put_string(l, c.token ? c.token : "");
        l += ",\"f\":" + std::to_string((unsigned)c.flags) + ",\"p\":" + std::to_string((int)c.precision);
        l += ",\"print\":";
        trace::put_string(l, trace::function_name((const void *)c.print).c_str());
        l += ",\"get\":";
        trace::put_string(l, trace::function_name((const void *)c.get).c_str());
        l += ",\"set\":";
        trace::put_string(l, trace::function_name((const void *)c.set).c_str());
        l += ",\"target\":";
        trace::put_string(l, trace::data_name(c.target).c_str());
        l += ",\"def\":";
        trace::put_float(l, c.def_value);
        const char *kind = nv_index_is_single(i) ? "single" : nv_index_is_group(i) ? "group" : "uber";
        l += std::string(",\"kind\":\"") + kind + "\"}\n";
        fputs(l.c_str(), f);
    }
}

void sim_dump_status(FILE *f) {
    for (int st = 0; st < 256; st++) {
        std::string l = "{\"st\":" + std::to_string(st) + ",\"msg\":";
        trace::put_string(l, get_status_message((stat_t)st));
        l += "}\n";
        fputs(l.c_str(), f);
    }
}
