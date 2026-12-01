// SPDX-License-Identifier: GPL-2.0-only
// Copyright (c) 2026 Riley Porter
/* Read-only segment lifecycle observation. Prep timestamps are NOT execution timestamps.
 * Observe after each simulated interrupt and external load request; the private runtime
 * counter is made link-visible with objcopy, as the simulator already does for command callbacks.
 * Main record ordinals identify prepared segments even when several share a DDA tick.
 */
#include "meta_record.h"
#include "recorder.h"
#include "g2core.h"
#include "canonical_machine.h"
#include "planner.h"
#include "stepper.h"
#include <cstring>

extern stRunSingleton_t observed_run asm("_ZL6st_run");
extern dda_timer_type dda_timer;

namespace meta_record {
namespace {
struct Segment {
    bool present = false;
    uint64_t record = 0, prepared = 0, start = 0, block = 0;
    uint32_t duration = 0;
};
Segment pending, active;
uint64_t block_ordinal = 0;
const void *last_context = nullptr, *last_buffer = nullptr, *last_ramp = nullptr;
float last_target[AXES] = {};

uint64_t block_id() {
    if (last_context != mr || last_buffer != mr->run_bf || last_ramp != mr->r ||
        memcmp(last_target, mr->target, sizeof(last_target))) {
        ++block_ordinal;
        last_context = mr;
        last_buffer = mr->run_bf;
        last_ramp = mr->r;
        memcpy(last_target, mr->target, sizeof(last_target));
    }
    return block_ordinal;
}

void emit(const Segment &s, const char *state, bool loaded) {
    fprintf(file(), "{\"t\":\"lifecycle\",\"record\":%llu,\"after_record\":%llu,\"prepared_k\":%llu,"
            "\"state\":\"%s\",\"block\":%llu,\"load_k\":", (unsigned long long)s.record,
            (unsigned long long)next_record(), (unsigned long long)s.prepared, state, (unsigned long long)s.block);
    if (loaded) { fprintf(file(), "%llu", (unsigned long long)s.start); }
    else { fputs("null", file()); }
    fprintf(file(), ",\"end_k\":%llu,\"duration_ticks\":%u}\n", (unsigned long long)rec::tick, s.duration);
}

void end_active(const char *state) {
    if (active.present) { emit(active, state, true); active.present = false; }
}
} // namespace

void prepared() {
    if (!file()) { return; }
    if (pending.present) { emit(pending, "cancelled", false); }
    pending = {true, next_record() - 1, rec::tick, 0, block_id(), st_pre.dda_ticks};
    // This is diagnostic only: the gate still reconstructs its direction from main-record steps.
    fprintf(file(), "{\"t\":\"planner\",\"record\":%llu,\"k\":%llu,\"motion_profile\":%u,\"unit\":[",
            (unsigned long long)pending.record, (unsigned long long)rec::tick, (unsigned)mr->gm.motion_profile);
    for (int a = 0; a < AXES; ++a) { fprintf(file(), "%s%.9g", a ? "," : "", mr->unit[a]); }
    fprintf(file(), "],\"exit_velocity\":%.9g,\"target_steps\":[", mr->r->exit_velocity);
    for (int m = 0; m < MOTORS; ++m) { fprintf(file(), "%s%.9g", m ? "," : "", mr->target_steps[m]); }
    fputs("],\"position_steps\":[", file());
    for (int m = 0; m < MOTORS; ++m) { fprintf(file(), "%s%.9g", m ? "," : "", mr->position_steps[m]); }
    fputs("]}\n", file());
}

void observe() {
    if (!file()) { return; }
    // Loader flips ownership only after copying the prep buffer to the runtime. Reset also
    // flips ownership, but leaves block_type intact and zeroes the runtime count.
    if (pending.present && st_pre.buffer_state == PREP_BUFFER_OWNED_BY_EXEC) {
        if (st_pre.block_type == BLOCK_TYPE_NULL && observed_run.dda_ticks_downcount) {
            end_active("completed");
            active = pending;
            active.start = rec::tick;
        } else {
            end_active("interrupted");
            emit(pending, "cancelled", false);
        }
        pending.present = false;
    }
    if (active.present && (!dda_timer.running || !observed_run.dda_ticks_downcount)) {
        const bool complete = dda_timer.running && rec::tick == active.start + active.duration;
        end_active(complete ? "completed" : "interrupted");
    }
}

void finish_motion() {
    if (!file()) { return; }
    end_active("interrupted");
    if (pending.present) { emit(pending, "never_loaded", false); pending.present = false; }
}
} // namespace meta_record
