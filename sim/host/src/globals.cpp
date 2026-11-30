// SPDX-License-Identifier: GPL-2.0-only
/*
 * globals.cpp - what g2core's main.cpp defines besides setup()/loop() (g2core simulator).
 */
#include "g2core.h"

stat_t status_code;  // used by the ritorno macro

char *get_status_message(stat_t status) { return ((char *)GET_TEXT_ITEM(stat_msg, status)); }
