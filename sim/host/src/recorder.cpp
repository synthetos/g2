// SPDX-License-Identifier: GPL-2.0-only
// Copyright (c) 2026 Riley Porter
/*
 * recorder.cpp - writes the main recording (recorder.h) and intercepts the executor -> stepper calls.
 *
 * The st_prep_* calls from planner/exec code are redirected here by the linker (--wrap, see the Makefile):
 * each is recorded with all its arguments, then passed to the real function in stepper.cpp.
 */
#include "recorder.h"
#include "meta_record.h"
#ifdef G2_SIM_TRACES
#include "trace_line.h"
#include "trace_planner.h"
#endif

#include <cmath>
#include <cstring>

#include "g2core.h"
#include "planner.h"
#include "stepper.h"

namespace rec {

uint64_t tick = 0;
static FILE *out_ = nullptr;
static FILE *steps_ = nullptr;
static uint32_t step_count_[MOTORS] = {};
static uint64_t hash_[MOTORS];

/// FNV-1a over each motor's (tick, direction) stream: a compact fingerprint of the exact step timing.
static void hash_mix(uint64_t &h, uint64_t v) {
    for (int i = 0; i < 8; i++) {
        h ^= (v >> (8 * i)) & 0xFF;
        h *= 0x100000001B3ULL;
    }
}

void open(FILE *out, FILE *steps) {
    out_ = out;
    steps_ = steps;
    for (auto &h : hash_) { h = 0xCBF29CE484222325ULL; }
}

void raw(const char *json_line) { meta_record::before_record(); fprintf(out_, "%s\n", json_line); }

void power_mode(uint8_t m, uint8_t mode) {
    if (out_) { meta_record::before_record(); fprintf(out_, "{\"t\":\"pm\",\"k\":%llu,\"m\":%u,\"v\":%u}\n", (unsigned long long)tick, m, mode); }
}

void power_call(uint8_t m, const char *kind, float value) {
    if (!out_) { return; }
    meta_record::before_record();
    fprintf(out_, "{\"t\":\"%s\",\"k\":%llu,\"m\":%u", kind, (unsigned long long)tick, m);
    if (!strcmp(kind, "me")) { fprintf(out_, ",\"v\":%.9g", value); }
    fprintf(out_, "}\n");
}

void enable(uint8_t m, bool on) {
    if (out_) { meta_record::before_record(); fprintf(out_, "{\"t\":\"en\",\"k\":%llu,\"m\":%u,\"v\":%d}\n", (unsigned long long)tick, m, on ? 1 : 0); }
}

void input(uint8_t n, bool active) {
    meta_record::before_record();
    fprintf(out_, "{\"t\":\"in\",\"k\":%llu,\"n\":%u,\"v\":%d}\n", (unsigned long long)tick, n, active ? 1 : 0);
}

/// A float as JSON: 9 significant digits round-trip a float exactly; non-finite values become strings.
static void num(float v) {
    if (std::isfinite(v)) {
        fprintf(out_, "%.9g", v);
    } else {
        fprintf(out_, "\"%s\"", std::isnan(v) ? "nan" : (v > 0 ? "inf" : "-inf"));
    }
}

static void nums(const float *v, int n) {
    fputc('[', out_);
    for (int i = 0; i < n; i++) {
        if (i) { fputc(',', out_); }
        num(v[i]);
    }
    fputc(']', out_);
}

void step(uint8_t m, uint8_t direction) {
    step_count_[m]++;
    hash_mix(hash_[m], (tick << 1) | direction);
    if (steps_) { fprintf(steps_, "%llu %u %u\n", (unsigned long long)tick, m, direction); }
}

void finish() {
    meta_record::before_record();
    fprintf(out_, "{\"t\":\"end\",\"k\":%llu,\"steps\":[", (unsigned long long)tick);
    for (int m = 0; m < MOTORS; m++) { fprintf(out_, "%s%u", m ? "," : "", step_count_[m]); }
    fprintf(out_, "],\"pos\":[");
    for (int m = 0; m < MOTORS; m++) {
        fprintf(out_, "%s%d", m ? "," : "", static_cast<HostMotor *>(Motors[m])->position);
    }
    fprintf(out_, "],\"hash\":[");
    for (int m = 0; m < MOTORS; m++) { fprintf(out_, "%s\"%016llx\"", m ? "," : "", (unsigned long long)hash_[m]); }
    fprintf(out_, "]}\n");
}

static void seg_head() { meta_record::before_record(); fprintf(out_, "{\"t\":\"seg\",\"k\":%llu", (unsigned long long)tick); }

static void line_out(const char *json_tail) { fprintf(out_, "%s}\n", json_tail); }

void seg_scalar(float v0, float v1, const float *steps, const float *fe, float dt) {
    seg_head();
    fputs(",\"v0\":", out_);
    num(v0);
    fputs(",\"v1\":", out_);
    num(v1);
    fputs(",\"st\":", out_);
    nums(steps, MOTORS);
    fputs(",\"fe\":", out_);
    nums(fe, MOTORS);
    fputs(",\"dt\":", out_);
    num(dt);
    line_out("");
}

void seg_vector(const float *v0, const float *v1, const float *steps, const float *fe, float dt) {
    seg_head();
    fputs(",\"v0\":", out_);
    nums(v0, MOTORS);
    fputs(",\"v1\":", out_);
    nums(v1, MOTORS);
    fputs(",\"st\":", out_);
    nums(steps, MOTORS);
    fputs(",\"fe\":", out_);
    nums(fe, MOTORS);
    fputs(",\"dt\":", out_);
    num(dt);
    line_out("");
}

void dwell(const char *kind, float ms) {
    meta_record::before_record();
    fprintf(out_, "{\"t\":\"%s\",\"k\":%llu,\"ms\":", kind, (unsigned long long)tick);
    num(ms);
    line_out("");
}

/// The command's value/flag arrays are not recorded: several callers fill them only partly (coolant), so
/// the rest is uninitialized stack memory, including pointer bits that change with address-space
/// randomization. The callbacks ignore those values; a command's effects show up as outputs and positions.
void command(const mpBuf_t *bf) {
    meta_record::before_record();
    fprintf(out_, "{\"t\":\"cmd\",\"k\":%llu,\"type\":%d,\"line\":%lu", (unsigned long long)tick,
            (int)bf->block_type, (unsigned long)bf->gm.linenum);
    line_out("");
}

void output(uint8_t pin, float level) {
    meta_record::before_record();
    fprintf(out_, "{\"t\":\"out\",\"k\":%llu,\"pin\":%u,\"v\":", (unsigned long long)tick, pin);
    num(level);
    line_out("");
}

void tx(const char *text) {
    meta_record::before_record();
    fprintf(out_, "{\"t\":\"tx\",\"k\":%llu,\"s\":\"", (unsigned long long)tick);
    for (const char *p = text; *p; p++) {
        unsigned char c = (unsigned char)*p;
        if (c == '"' || c == '\\') {
            fprintf(out_, "\\%c", c);
        } else if (c == '\n') {
            // line endings are part of every reply; leave them out
        } else if (c < 0x20) {
            fprintf(out_, "\\u%04x", c);
        } else {
            fputc(c, out_);
        }
    }
    line_out("\"");
}

}  // namespace rec

// --- outputs and motors -------------------------------------------------------------------------------------

void record_output(uint8_t ext_pin_number, float level) { rec::output(ext_pin_number, level); }

void HostMotor::stepStart() {
    position += (direction == 0) ? 1 : -1;
    rec::step(index, direction);
}

void HostMotor::setDirection(uint8_t new_direction) { direction = new_direction; }

// --- executor -> stepper interception (linker --wrap) -------------------------------------------------------

stat_t __real_st_prep_line_s(float, float, const float[], const float[], float) asm("__real__Z12st_prep_lineffPKfS0_f");
stat_t __real_st_prep_line_v(const float[], const float[], const float[], const float[], float) asm("__real__Z12st_prep_linePKfS0_S0_S0_f");
void __real_st_prep_dwell(float) asm("__real__Z13st_prep_dwellf");
void __real_st_prep_command(void *) asm("__real__Z15st_prep_commandPv");
void __real_st_prep_oob_dwell(float) asm("__real__Z25st_prep_out_of_band_dwellf");

stat_t wrap_st_prep_line_s(float v0, float v1, const float steps[], const float fe[], float dt) asm("__wrap__Z12st_prep_lineffPKfS0_f");
// Each also records into the planner trace when the planner/exec unit makes the call (trace_planner.h).
#ifdef G2_SIM_TRACES
namespace {
struct PlannerCall {
    bool on = ltrace::import_recording();
    trace::Line args;
    PlannerCall() {
        if (on) { ltrace::begin_import(); }
    }
    void end(const char *fn, const std::string &ret) {
        if (on) { ltrace::end_import(fn, args.str(), ret); }
    }
};
}  // namespace
#endif

stat_t wrap_st_prep_line_s(float v0, float v1, const float steps[], const float fe[], float dt) {
    rec::seg_scalar(v0, v1, steps, fe, dt);
#ifdef G2_SIM_TRACES
    PlannerCall pc{};
    if (pc.on) {
        pc.args.f(v0);
        pc.args.f(v1);
        pc.args.floats(steps, MOTORS);
        pc.args.floats(fe, MOTORS);
        pc.args.f(dt);
    }
#endif
    stat_t r = __real_st_prep_line_s(v0, v1, steps, fe, dt);
    if (r == STAT_OK) { meta_record::prepared(); }
#ifdef G2_SIM_TRACES
    pc.end("st_prep_line", std::to_string((long)r));
#endif
    return r;
}

stat_t wrap_st_prep_line_v(const float v0[], const float v1[], const float steps[], const float fe[], float dt) asm("__wrap__Z12st_prep_linePKfS0_S0_S0_f");
stat_t wrap_st_prep_line_v(const float v0[], const float v1[], const float steps[], const float fe[], float dt) {
    rec::seg_vector(v0, v1, steps, fe, dt);
#ifdef G2_SIM_TRACES
    PlannerCall pc{};
    if (pc.on) {
        pc.args.floats(v0, MOTORS);
        pc.args.floats(v1, MOTORS);
        pc.args.floats(steps, MOTORS);
        pc.args.floats(fe, MOTORS);
        pc.args.f(dt);
    }
#endif
    stat_t r = __real_st_prep_line_v(v0, v1, steps, fe, dt);
    if (r == STAT_OK) { meta_record::prepared(); }
#ifdef G2_SIM_TRACES
    pc.end("st_prep_line", std::to_string((long)r));
#endif
    return r;
}

void wrap_st_prep_dwell(float ms) asm("__wrap__Z13st_prep_dwellf");
void wrap_st_prep_dwell(float ms) {
    rec::dwell("dwell", ms);
#ifdef G2_SIM_TRACES
    PlannerCall pc{};
    if (pc.on) { pc.args.f(ms); }
#endif
    __real_st_prep_dwell(ms);
#ifdef G2_SIM_TRACES
    pc.end("st_prep_dwell", "");
#endif
}

void wrap_st_prep_oob_dwell(float ms) asm("__wrap__Z25st_prep_out_of_band_dwellf");
void wrap_st_prep_oob_dwell(float ms) {
    rec::dwell("oobdwell", ms);
#ifdef G2_SIM_TRACES
    PlannerCall pc{};
    if (pc.on) { pc.args.f(ms); }
#endif
    __real_st_prep_oob_dwell(ms);
#ifdef G2_SIM_TRACES
    pc.end("st_prep_out_of_band_dwell", "");
#endif
}

void wrap_st_prep_command(void *bf) asm("__wrap__Z15st_prep_commandPv");
void wrap_st_prep_command(void *bf) {
    rec::command(static_cast<const mpBuf_t *>(bf));
#ifdef G2_SIM_TRACES
    PlannerCall pc{};
    if (pc.on) { pc.args.buffer(bf); }
#endif
    __real_st_prep_command(bf);
#ifdef G2_SIM_TRACES
    pc.end("st_prep_command", "");
#endif
}

void xio_record_tx(const char *text) { rec::tx(text); }
