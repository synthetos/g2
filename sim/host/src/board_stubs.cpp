// SPDX-License-Identifier: GPL-2.0-only
/*
 * board_stubs.cpp - the host board (g2core simulator): the objects board/gquintic and main.cpp define on the
 * board, as recorders or no-ops.
 */
#include "g2core.h"
#include "stepper.h"

namespace Motate {
HostSysTick SysTickTimer;
}

// Profiling pins (main.cpp on the board).
OutputPin<Motate::kDebug1_PinNumber> debug_pin1;
OutputPin<Motate::kDebug2_PinNumber> debug_pin2;
OutputPin<Motate::kDebug3_PinNumber> debug_pin3;

// Motors (board_stepper.cpp on the board).
HostMotor motor_1{0};
HostMotor motor_2{1};
HostMotor motor_3{2};
HostMotor motor_4{3};
HostMotor motor_5{4};
Stepper* const Motors[MOTORS] = {&motor_1, &motor_2, &motor_3, &motor_4, &motor_5};

void board_stepper_init() {}
