// SPDX-License-Identifier: GPL-2.0-only
// Copyright (c) 2026 Riley Porter
/*
 * trace_cycles.cpp - the cycles trace (see trace_cycles.h).
 */
#include "g2core.h"
#include "canonical_machine.h"
#include "kinematics_cartesian.h"
#include "trace_cm.h"
#include "trace_cycles.h"

extern CartesianKinematics<AXES, MOTORS> cartesian_kinematics;

namespace ytrace {
namespace {
ctrace::Recorder recorder;

/// The kinematics state homing reads and writes (motor map; motors held during multi-motor axis homing).
ctrace::State kinematics_state() {
    ctrace::State s;
    std::string map = "[", hold = "[";
    for (int m = 0; m < MOTORS; m++) {
        map += (m ? "," : "") + std::to_string(cartesian_kinematics.motor_map[m]);
        hold += (m ? "," : "") + std::to_string((int)cartesian_kinematics.hold_motor[m]);
    }
    s.emplace_back("kn.motor_map", map + "]");
    s.emplace_back("kn.hold_motor", hold + "]");
    return s;
}
}

void open(FILE *f) {
    recorder.open(f);
    recorder.set_run_length(true);
    recorder.set_extra_state(kinematics_state);
}
void close() { recorder.close(); }
bool entry_recording() { return recorder.entry_recording(); }
bool import_recording() { return recorder.import_recording(); }
void begin_entry(const char *fn, const std::string &args) { recorder.begin_entry(fn, args); }
void end_entry(const std::string &ret) { recorder.end_entry(ret); }
void begin_import() { recorder.begin_import(); }
void end_import(const char *fn, const std::string &args, const std::string &ret) { recorder.end_import(fn, args, ret); }

// The callbacks' first tests, as in cycle_homing.cpp and cycle_probing.cpp.
bool homing_callback_idle() { return cm->cycle_type != CYCLE_HOMING; }
bool probing_callback_idle() { return (cm->cycle_type != CYCLE_PROBE) && (cm->probe_state[0] != PROBE_WAITING); }

bool is_cycle_callback(const std::string &name) {
    return name == "_homing_axis_move_callback" || name == "_motion_end_callback";
}

}  // namespace ytrace
