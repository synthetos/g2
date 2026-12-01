// SPDX-License-Identifier: GPL-2.0-only
// Copyright (c) 2026 Riley Porter
/*
 * temperature_stub.cpp - host stand-in (g2core simulator) for temperature.cpp, which drives heater and fan
 * hardware (PWM FETs, thermistor ADCs). The simulator has no heaters: settings read back as zero and accept
 * writes without effect.
 */
#include "g2core.h"
#include "config.h"
#include "temperature.h"

void temperature_init() {}
void temperature_reset() {}
stat_t temperature_callback() { return STAT_OK; }

static stat_t zero(nvObj_t *nv) {
    nv->value_flt = 0;
    nv->valuetype = TYPE_FLOAT;
    return STAT_OK;
}
static stat_t ignore(nvObj_t *) { return STAT_OK; }

stat_t cm_get_heater_enable(nvObj_t *nv) { return zero(nv); }
stat_t cm_set_heater_enable(nvObj_t *nv) { return ignore(nv); }
stat_t cm_get_heater_p(nvObj_t *nv) { return zero(nv); }
stat_t cm_set_heater_p(nvObj_t *nv) { return ignore(nv); }
stat_t cm_get_heater_i(nvObj_t *nv) { return zero(nv); }
stat_t cm_set_heater_i(nvObj_t *nv) { return ignore(nv); }
stat_t cm_get_heater_d(nvObj_t *nv) { return zero(nv); }
stat_t cm_set_heater_d(nvObj_t *nv) { return ignore(nv); }
stat_t cm_get_heater_f(nvObj_t *nv) { return zero(nv); }
stat_t cm_set_heater_f(nvObj_t *nv) { return ignore(nv); }
stat_t cm_get_pid_p(nvObj_t *nv) { return zero(nv); }
stat_t cm_get_pid_i(nvObj_t *nv) { return zero(nv); }
stat_t cm_get_pid_d(nvObj_t *nv) { return zero(nv); }
stat_t cm_get_pid_f(nvObj_t *nv) { return zero(nv); }
float cm_get_set_temperature(const uint8_t) { return 0; }
stat_t cm_get_set_temperature(nvObj_t *nv) { return zero(nv); }
void cm_set_set_temperature(const uint8_t, const float) {}
stat_t cm_set_set_temperature(nvObj_t *nv) { return ignore(nv); }
float cm_get_fan_power(const uint8_t) { return 0; }
stat_t cm_get_fan_power(nvObj_t *nv) { return zero(nv); }
void cm_set_fan_power(const uint8_t, const float) {}
stat_t cm_set_fan_power(nvObj_t *nv) { return ignore(nv); }
stat_t cm_get_fan_min_power(nvObj_t *nv) { return zero(nv); }
stat_t cm_set_fan_min_power(nvObj_t *nv) { return ignore(nv); }
stat_t cm_get_fan_low_temp(nvObj_t *nv) { return zero(nv); }
stat_t cm_set_fan_low_temp(nvObj_t *nv) { return ignore(nv); }
stat_t cm_get_fan_high_temp(nvObj_t *nv) { return zero(nv); }
stat_t cm_set_fan_high_temp(nvObj_t *nv) { return ignore(nv); }
bool cm_get_at_temperature(const uint8_t) { return true; }
stat_t cm_get_at_temperature(nvObj_t *nv) { return zero(nv); }
float cm_get_heater_output(const uint8_t) { return 0; }
stat_t cm_get_heater_output(nvObj_t *nv) { return zero(nv); }
stat_t cm_get_heater_adc(nvObj_t *nv) { return zero(nv); }
float cm_get_temperature(const uint8_t) { return 0; }
stat_t cm_get_temperature(nvObj_t *nv) { return zero(nv); }
stat_t cm_get_thermistor_resistance(nvObj_t *nv) { return zero(nv); }
stat_t cm_get_thermistor_voltage(nvObj_t *nv) { return zero(nv); }
