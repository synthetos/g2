// SPDX-License-Identifier: GPL-2.0-only
// Copyright (c) 2026 Riley Porter
/* Settings in force at each observable simulator event, without changing the main recording.
 * Compare numeric snapshots before serializing: normal DDA/controller polling writes nothing.
 * before_record is the zero-based ordinal of the next main record, so several config replies
 * and segments at one DDA tick can still be joined without guessing which settings came first.
 */
#include "meta_record.h"
#include "recorder.h"
#include "g2core.h"
#include "canonical_machine.h"
#include "stepper.h"
#include <cstring>

namespace meta_record {
namespace {
FILE *output = nullptr;
bool initialized = false, have_previous = false;
uint64_t ordinal = 0;
struct Axis {
    float jerk_max, jerk_high, velocity_max, feedrate_max;
};
struct Motor {
    float steps_per_unit;
    uint32_t axis;
};
struct Snapshot {
    float jt;
    Axis axes[AXES];
    Motor motors[MOTORS];
};
Snapshot previous{};

Snapshot capture() {
    Snapshot s{};
    s.jt = cm->junction_integration_time;
    for (int a = 0; a < AXES; ++a) {
        const auto &v = cm->a[a];
        s.axes[a] = {v.jerk_max, v.jerk_high, v.velocity_max, v.feedrate_max};
    }
    for (int m = 0; m < MOTORS; ++m) {
        const auto &v = st_cfg.mot[m];
        s.motors[m] = {v.steps_per_unit, v.motor_map};
    }
    return s;
}

void write(const Snapshot &s) {
    fprintf(output, "{\"t\":\"settings\",\"version\":1,\"k\":%llu,\"before_record\":%llu,\"jt\":%.9g,\"axes\":[",
            (unsigned long long)rec::tick, (unsigned long long)ordinal, s.jt);
    for (int a = 0; a < AXES; ++a) {
        const auto &v = s.axes[a];
        fprintf(output, "%s{\"jerk_max\":%.9g,\"jerk_high\":%.9g,\"velocity_max\":%.9g,\"feedrate_max\":%.9g}",
                a ? "," : "", v.jerk_max, v.jerk_high, v.velocity_max, v.feedrate_max);
    }
    fputs("],\"motors\":[", output);
    for (int m = 0; m < MOTORS; ++m) {
        fprintf(output, "%s{\"axis\":%u,\"steps_per_unit\":%.9g}", m ? "," : "",
                s.motors[m].axis, s.motors[m].steps_per_unit);
    }
    fputs("]}\n", output);
}
} // namespace

void open(FILE *out) {
    output = out;
    fprintf(output, "{\"t\":\"meta_header\",\"version\":1,\"dda_hz\":%lu}\n", (unsigned long)FREQUENCY_DDA);
}
FILE *file() { return output; }
uint64_t next_record() { return ordinal; }
void ready() { initialized = true; poll(); }
void poll() {
    if (!output || !initialized) { return; }
    const Snapshot s = capture();
    if (!have_previous || memcmp(&s, &previous, sizeof(s))) {
        previous = s;
        have_previous = true;
        write(s);
    }
}
void before_record() { observe(); poll(); ++ordinal; }
void close() {
    observe();
    finish_motion();
    poll();
    if (output) { fclose(output); output = nullptr; }
}
} // namespace meta_record
