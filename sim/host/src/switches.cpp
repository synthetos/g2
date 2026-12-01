// SPDX-License-Identifier: GPL-2.0-only
// Copyright (c) 2026 Riley Porter
/*
 * switches.cpp - simulated switches: digital inputs driven by the machine's position (see switches.h).
 */
#include "g2core.h"
#include "board_gpio.h"
#include "stepper.h"
#include "board_stepper.h"
#include "kinematics_cartesian.h"
#include "recorder.h"
#include "switches.h"
#include <cmath>

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>

extern CartesianKinematics<AXES, MOTORS> cartesian_kinematics;

namespace {

struct Rule {
    int input;        // 1-based digital input number
    int axis;         // AXIS_X ...
    char op[3];       // "<", "<=", ">", ">="
    float mm;         // threshold, in the axis's units
    bool active;      // current state
    bool known;       // evaluated at least once
};

std::vector<Rule> rules;
int32_t last_position[MOTORS];
bool evaluated = false;

HostDigitalInput *const inputs[] = {&din1, &din2, &din3, &din4, &din5, &din6, &din7, &din8, &din9, &din10};

int axis_index(char c) {
    const char *names = "XYZABC";
    const char *p = strchr(names, c);
    return (p && c) ? (int)(p - names) : -1;
}

/// The first motor mapped to `axis`, or -1.
int motor_for(int axis) {
    for (int m = 0; m < MOTORS; m++) {
        if (cartesian_kinematics.motor_map[m] == axis) { return m; }
    }
    return -1;
}

bool compare(float pos, const Rule &r) {
    if (!strcmp(r.op, "<")) { return pos < r.mm; }
    if (!strcmp(r.op, "<=")) { return pos <= r.mm; }
    if (!strcmp(r.op, ">")) { return pos > r.mm; }
    return pos >= r.mm;
}

void evaluate(Rule &r) {
    const int m = motor_for(r.axis);
    if (m < 0) { return; }
    const float steps_per_unit = cartesian_kinematics.steps_per_unit[m];
    if (!(steps_per_unit > 0)) { return; }  // not configured yet (NaN or 0 before the setup preamble)
    const float pos = (float)static_cast<HostMotor *>(Motors[m])->position / steps_per_unit;
    const bool active = compare(pos, r);
    if (r.known && active == r.active) { return; }
    r.active = active;
    r.known = true;
    HostDigitalInput *in = inputs[r.input - 1];
    rec::input((uint8_t)r.input, active);
    in->setLevel(active != (in->polarity == IO_ACTIVE_LOW));  // raw level: active-low inputs are low when active
}

}  // namespace

bool switches_add(const char *spec) {
    char axis = 0, op[3] = {0};
    int input = 0;
    float mm = 0;
    char trailing;
    if (sscanf(spec, "%d %c %2[<>=] %f %c", &input, &axis, op, &mm, &trailing) != 4) { return false; }
    const int a = axis_index(axis);
    if (!std::isfinite(mm) || input < 1 || input > 10 || a < 0) { return false; }
    Rule r{input, a, {op[0], op[1], 0}, mm, false, false};
    if (strcmp(r.op, "<") && strcmp(r.op, "<=") && strcmp(r.op, ">") && strcmp(r.op, ">=")) { return false; }
    rules.push_back(r);
    return true;
}

void switches_update() {
    if (rules.empty()) { return; }
    bool moved = !evaluated;
    for (int m = 0; m < MOTORS; m++) {
        const int32_t p = static_cast<HostMotor *>(Motors[m])->position;
        if (p != last_position[m]) {
            last_position[m] = p;
            moved = true;
        }
    }
    if (!moved) { return; }
    evaluated = true;
    for (auto &r : rules) { evaluate(r); }
}
