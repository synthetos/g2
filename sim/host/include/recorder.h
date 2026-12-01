// SPDX-License-Identifier: GPL-2.0-only
// Copyright (c) 2026 Riley Porter
/*
 * recorder.h - the g2core simulator's output: one JSON object per line (see docs/simulator.md).
 *
 *   {"t":"seg",...}   a segment handed to the stepper (st_prep_line), with its arguments
 *   {"t":"dwell",...} st_prep_dwell / st_prep_out_of_band_dwell
 *   {"t":"cmd",...}   a synchronized command (st_prep_command)
 *   {"t":"out",...}   an output pin changed (spindle, coolant, ...)
 *   {"t":"in",...}    a simulated switch changed a digital input (switches.h)
 *   {"t":"pm",...}    a motor's power mode was set; {"t":"en",...} a motor's enable output changed (host_motor.h)
 *   {"t":"tx",...}    a line the firmware sent to the host
 *   {"t":"end",...}   per-motor step counts, final positions and step-stream hashes
 *
 * "k" is the DDA tick (400 kHz) at which the event happened.
 */
#ifndef RECORDER_H_ONCE
#define RECORDER_H_ONCE

#include <cstdint>
#include <cstdio>

namespace rec {

/// DDA ticks since start; the simulation advances it.
extern uint64_t tick;

/// Start recording to `out`; with `steps`, also write every step edge there (large).
void open(FILE *out, FILE *steps);

/// Write a raw JSON line (the header).
void raw(const char *json_line);

/// A step pulse began on motor `m` (stepStart from the DDA interrupt).
void step(uint8_t m, uint8_t direction);

/// A simulated switch changed digital input `n` (switches.cpp); `active` is its logical state.
void input(uint8_t n, bool active);

/// Write the summary line.
void finish();

}  // namespace rec

#endif
