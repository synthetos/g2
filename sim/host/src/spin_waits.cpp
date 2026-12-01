// SPDX-License-Identifier: GPL-2.0-only
// Copyright (c) 2026 Riley Porter
#include "meta_record.h"
/*
 * spin_waits.cpp - main-loop busy-waits: let the simulated interrupts run while g2core spins.
 *
 * _goto_stored_position() (G28, G30) waits for a planner buffer with `while (mp_planner_is_full(mp));`. On the
 * board the stepper and exec interrupts keep running during the spin and free a buffer. In the simulator,
 * interrupts only run between controller passes, so the spin would never end.
 *
 * The wrapper detects a spin: a "full" answer when the previous answer was also "full" and no simulated time has
 * passed since. Each further iteration then advances one DDA tick, so the spin ends within 2.5 us of a buffer
 * being freed, as on the board. A single check (the controller's) is unaffected, so motion timing elsewhere is
 * unchanged.
 */
#include "g2core.h"
#include "planner.h"
#include "recorder.h"
#ifdef G2_SIM_TRACES
#include "trace_cm.h"
#include "trace_planner.h"
#include "trace_line.h"
#endif

void sim_spin_tick();  // main.cpp

bool real_mp_planner_is_full(const mpPlanner_t *mp) asm("__real__Z18mp_planner_is_fullPK9mpPlanner");
bool wrap_mp_planner_is_full(const mpPlanner_t *mp) asm("__wrap__Z18mp_planner_is_fullPK9mpPlanner");

static bool spin_aware_is_full(const mpPlanner_t *mp, uint64_t &last_full_tick);

bool wrap_mp_planner_is_full(const mpPlanner_t *mp) {
    static uint64_t last_full_tick = UINT64_MAX;
#ifdef G2_SIM_TRACES
    const bool ci = ctrace::import_recording();  // the canonical-machine trace records this call
    if (ci) { ctrace::begin_import(); }
#endif
    const bool full = spin_aware_is_full(mp, last_full_tick);
#ifdef G2_SIM_TRACES
    if (ci) {
        trace::Line args;
        args.planner(mp);
        ctrace::end_import("mp_planner_is_full", args.str(), full ? "1" : "0");
    }
#endif
    return full;
}

/// The spin detection: a "full" answer right after another with no time passed advances one tick.
static bool spin_aware_is_full(const mpPlanner_t *mp, uint64_t &last_full_tick) {
    const bool full = real_mp_planner_is_full(mp);
    if (!full) {
        last_full_tick = UINT64_MAX;
        return false;
    }
    if (last_full_tick == rec::tick) { sim_spin_tick(); }
    last_full_tick = rec::tick;
    return true;
}

// --- the stepper's environment, for the planner trace (trace_planner.h "busy" and "load" records) ---

#ifdef G2_SIM_TRACES
bool real_is_a_toolhead_busy() asm("__real__Z18is_a_toolhead_busyv");
bool wrap_is_a_toolhead_busy() asm("__wrap__Z18is_a_toolhead_busyv");
bool wrap_is_a_toolhead_busy() {
    static bool last = false;
    const bool busy = real_is_a_toolhead_busy();
    if (busy != last) { ltrace::note(busy ? "busy1" : "busy0"); }  // only changes; recorded as "busy" with "v"
    last = busy;
    return busy;
}

#endif

void real_st_request_load_move() asm("__real__Z20st_request_load_movev");
void wrap_st_request_load_move() asm("__wrap__Z20st_request_load_movev");
void wrap_st_request_load_move() {
#ifdef G2_SIM_TRACES
    ltrace::note("load");
#endif
    real_st_request_load_move();
    meta_record::observe();
}
