// SPDX-License-Identifier: GPL-2.0-only
// Copyright (c) 2026 Riley Porter
/* Undefined upstream base-class methods are normally optimized away: concrete hardware and
 * kinematics classes override them. Instrumented constructors retain the base vtables.
 * Supply fail-fast definitions only for the sanitizer build, never silent substitute behavior.
 * A call here is a simulator error; every reached method must have a real implementation.
 */
#include "g2core.h"
#include "gpio.h"
#include "spindle.h"
#include "kinematics.h"
#include <cstdio>
#include <cstdlib>

[[noreturn]] static void missing_base(const char *name) {
    fprintf(stderr, "g2core-sim: undefined base method reached: %s\n", name);
    abort();
}

bool gpioDigitalInput::getState() { missing_base("gpioDigitalInput::getState"); }
inputAction gpioDigitalInput::getAction() { missing_base("gpioDigitalInput::getAction"); }
bool gpioDigitalInput::setAction(const inputAction) { missing_base("gpioDigitalInput::setAction"); }
ioEnabled gpioDigitalInput::getEnabled() { missing_base("gpioDigitalInput::getEnabled"); }
bool gpioDigitalInput::setEnabled(const ioEnabled) { missing_base("gpioDigitalInput::setEnabled"); }
ioPolarity gpioDigitalInput::getPolarity() { missing_base("gpioDigitalInput::getPolarity"); }
bool gpioDigitalInput::setPolarity(const ioPolarity) { missing_base("gpioDigitalInput::setPolarity"); }
bool gpioDigitalInput::setExternalNumber(const uint8_t) { missing_base("gpioDigitalInput::setExternalNumber"); }
const uint8_t gpioDigitalInput::getExternalNumber() { missing_base("gpioDigitalInput::getExternalNumber"); }
void gpioDigitalInput::setLockout(const uint16_t) { missing_base("gpioDigitalInput::setLockout"); }
ioEnabled gpioDigitalOutput::getEnabled() { missing_base("gpioDigitalOutput::getEnabled"); }
bool gpioDigitalOutput::setEnabled(const ioEnabled) { missing_base("gpioDigitalOutput::setEnabled"); }
ioPolarity gpioDigitalOutput::getPolarity() { missing_base("gpioDigitalOutput::getPolarity"); }
bool gpioDigitalOutput::setPolarity(const ioPolarity) { missing_base("gpioDigitalOutput::setPolarity"); }
float gpioDigitalOutput::getValue() { missing_base("gpioDigitalOutput::getValue"); }
bool gpioDigitalOutput::setValue(const float) { missing_base("gpioDigitalOutput::setValue"); }
float gpioDigitalOutput::getFrequency() { missing_base("gpioDigitalOutput::getFrequency"); }
bool gpioDigitalOutput::setFrequency(const float) { missing_base("gpioDigitalOutput::setFrequency"); }
bool gpioDigitalOutput::setExternalNumber(const uint8_t) { missing_base("gpioDigitalOutput::setExternalNumber"); }
const uint8_t gpioDigitalOutput::getExternalNumber() { missing_base("gpioDigitalOutput::getExternalNumber"); }
ioEnabled gpioAnalogInput::getEnabled() { missing_base("gpioAnalogInput::getEnabled"); }
bool gpioAnalogInput::setEnabled(const ioEnabled) { missing_base("gpioAnalogInput::setEnabled"); }
float gpioAnalogInput::getValue() { missing_base("gpioAnalogInput::getValue"); }
float gpioAnalogInput::getResistance() { missing_base("gpioAnalogInput::getResistance"); }
gpioAnalogInput::AnalogInputType_t gpioAnalogInput::getType() { missing_base("gpioAnalogInput::getType"); }
bool gpioAnalogInput::setType(const AnalogInputType_t) { missing_base("gpioAnalogInput::setType"); }
gpioAnalogInput::AnalogCircuit_t gpioAnalogInput::getCircuit() { missing_base("gpioAnalogInput::getCircuit"); }
bool gpioAnalogInput::setCircuit(const AnalogCircuit_t) { missing_base("gpioAnalogInput::setCircuit"); }
float gpioAnalogInput::getParameter(const uint8_t p) { missing_base("gpioAnalogInput::getParameter"); }
bool gpioAnalogInput::setParameter(const uint8_t p, const float v) { missing_base("gpioAnalogInput::setParameter"); }
bool gpioAnalogInput::setExternalNumber(const uint8_t) { missing_base("gpioAnalogInput::setExternalNumber"); }
const uint8_t gpioAnalogInput::getExternalNumber() { missing_base("gpioAnalogInput::getExternalNumber"); }
void gpioAnalogInput::startSampling() { missing_base("gpioAnalogInput::startSampling"); }
void ToolHead::init() { missing_base("ToolHead::init"); }
void ToolHead::pause() { missing_base("ToolHead::pause"); }
void ToolHead::resume() { missing_base("ToolHead::resume"); }
float ToolHead::get_speed() { missing_base("ToolHead::get_speed"); }
float ToolHead::get_override() { missing_base("ToolHead::get_override"); }
bool ToolHead::get_override_enable() { missing_base("ToolHead::get_override_enable"); }
spDirection ToolHead::get_direction() { missing_base("ToolHead::get_direction"); }
void ToolHead::engage(const GCodeState_t &gm) { missing_base("ToolHead::engage"); }
bool ToolHead::is_on() { missing_base("ToolHead::is_on"); }
template <> void KinematicsBase<AXES, MOTORS>::configure(const float *, const int8_t *) { missing_base("KinematicsBase::configure"); }
template <> void KinematicsBase<AXES, MOTORS>::forward_kinematics(const float *, float *) { missing_base("KinematicsBase::forward_kinematics"); }
template <> void KinematicsBase<AXES, MOTORS>::get_position(float *) { missing_base("KinematicsBase::get_position"); }
template <> void KinematicsBase<AXES, MOTORS>::sync_encoders(const float *, const float *) { missing_base("KinematicsBase::sync_encoders"); }
