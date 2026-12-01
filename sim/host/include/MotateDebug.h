// SPDX-License-Identifier: GPL-2.0-only
// Copyright (c) 2026 Riley Porter
/*
 * MotateDebug.h - host stand-in (g2core simulator). The real header provides ITM/semihosting debug output;
 * stepper.cpp still includes it but no longer uses it (its debug statements were removed upstream).
 */
#ifndef MOTATEDEBUG_H_ONCE
#define MOTATEDEBUG_H_ONCE
#include "MotatePins.h"
#include "MotateUtilities.h"
#endif
