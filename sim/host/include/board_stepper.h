// SPDX-License-Identifier: GPL-2.0-only
/*
 * board_stepper.h - host stand-in (g2core simulator) for board/gquintic/board_stepper.h. The board declares its
 * Trinamic driver objects here; on the host, motor_1..motor_5 are recording HostMotors (host_motor.h).
 */
#ifndef BOARD_STEPPER_H_ONCE
#define BOARD_STEPPER_H_ONCE

#include "host_motor.h"

extern HostMotor motor_1;
extern HostMotor motor_2;
extern HostMotor motor_3;
extern HostMotor motor_4;
extern HostMotor motor_5;

extern Stepper* const Motors[MOTORS];
void board_stepper_init();

#endif
