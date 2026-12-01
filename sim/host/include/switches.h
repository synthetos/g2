// SPDX-License-Identifier: GPL-2.0-only
// Copyright (c) 2026 Riley Porter
/*
 * switches.h - simulated switches for homing, probing and limits.
 *
 * A corpus line ";@switch <input> <axis> <op> <value>" (for example ";@switch 1 X <= -20") makes digital input
 * <input> active while the axis's position satisfies the comparison. The position is the physical one: the
 * net steps of the first motor mapped to the axis divided by its steps per unit, so it doesn't move when
 * g2core resets its own coordinates (homing sets zero; the switch stays where it is on the machine).
 *
 * The rules are evaluated after every DDA tick in which a motor stepped. A change drives the input's level,
 * which runs the pin-change handler as the board's input interrupt would (homing, probing, limit, e-stop
 * actions), between two ticks like the simulator's other interrupts. Each change is recorded as
 * {"t":"in","k":<tick>,"n":<input>,"v":0|1} (v: active).
 */
#ifndef SWITCHES_H_ONCE
#define SWITCHES_H_ONCE

/// Add a rule from "<input> <axis> <op> <value>"; false if it doesn't parse.
bool switches_add(const char *spec);

/// Re-evaluate the rules if a motor moved (called after each DDA tick).
void switches_update();

#endif
