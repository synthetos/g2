// Adapted portions retain their original copyright and component-license notice below.
/*
 * gpio.h - Digital IO  handling functions
 * This file is part of the g2core project
 *
 * Copyright (c) 2015 - 2019 Alden S. Hart, Jr.
 * Copyright (c) 2015 - 2019 Robert Giseburt
 *
 * This file ("the software") is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License, version 2 as published by the
 * Free Software Foundation. You should have received a copy of the GNU General Public
 * License, version 2 along with the software.  If not, see <http://www.gnu.org/licenses/>.
 *
 * As a special exception, you may use this file as part of a software library without
 * restriction. Specifically, if other files instantiate templates or use macros or
 * inline functions from this file, or you compile this file and link it with  other
 * files to produce an executable, this file does not by itself cause the resulting
 * executable to be covered by the GNU General Public License. This exception does not
 * however invalidate any other reasons why the executable file might be covered by the
 * GNU General Public License.
 *
 * THE SOFTWARE IS DISTRIBUTED IN THE HOPE THAT IT WILL BE USEFUL, BUT WITHOUT ANY
 * WARRANTY OF ANY KIND, EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES
 * OF MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT
 * SHALL THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 * LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM, OUT OF
 * OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE SOFTWARE.
 */
// New adaptation work:
// Copyright (c) 2026 Riley Porter


/*
 * host_gpio.h - the g2core simulator's pins: concrete gpio.h interfaces with a simulated level instead of a pin.
 *
 * The logic is copied from gpio.h's gpioDigitalInputPin / gpioDigitalOutputPin (enable, polarity, proxy
 * numbers, lockout, handler dispatch); only the physical pin is replaced:
 * - HostDigitalInput: setLevel() is the raw pin level; a change runs pin_changed(), as the pin interrupt does
 *   on the board, so homing and probing see input changes exactly as the firmware would;
 * - HostDigitalOutput: the level is stored, and every change is written to the I/O timeline (spindle,
 *   coolant, outputs synchronized with motion);
 * - HostAnalogInput: an enabled input that reads 0 (no heaters or sensors in the simulator).
 */
#ifndef HOST_GPIO_H_ONCE
#define HOST_GPIO_H_ONCE

#include "gpio.h"
#ifdef G2_SIM_TRACES
#include "trace_cycles.h"
#include "trace_line.h"
#endif

/// Called by HostDigitalOutput when an output's level changes (host/src/recorder.cpp).
void record_output(uint8_t ext_pin_number, float level);

struct HostDigitalInput final : gpioDigitalInput {
    ioEnabled enabled;
    ioPolarity polarity;
    inputAction action = INPUT_ACTION_NONE;
    inputEdgeFlag edge = INPUT_EDGE_NONE;
    const uint8_t ext_pin_number;
    uint8_t proxy_pin_number = 0;
    uint16_t lockout_ms = 0;
    Motate::Timeout lockout_timer;
    bool level = false;  // the simulated raw pin level

    HostDigitalInput(const ioEnabled _enabled, const ioPolarity _polarity, const uint8_t _ext_pin_number,
                     const uint8_t _proxy_pin_number)
        : enabled{_enabled}, polarity{_polarity}, ext_pin_number{_ext_pin_number} {
        // an active-low input is pulled up on the board, so it idles high
        level = (polarity == IO_ACTIVE_LOW);
        setExternalNumber(_proxy_pin_number);
    }

    /// Drive the simulated pin; a change behaves like the board's pin-change interrupt.
    void setLevel(bool new_level) {
        if (new_level == level) { return; }
        level = new_level;
        pin_changed();
    }

    bool getState() override {
        if (enabled <= IO_DISABLED) { return false; }
        return (polarity == IO_ACTIVE_HIGH) ? level : !level;
    }
    inputAction getAction() override { return action; }
    bool setAction(const inputAction a) override {
        action = a;
        return true;
    }
    ioEnabled getEnabled() override { return enabled; }
    bool setEnabled(const ioEnabled m) override {
        if (enabled == IO_UNAVAILABLE) { return false; }
        enabled = m;
        return true;
    }
    ioPolarity getPolarity() override { return polarity; }
    bool setPolarity(const ioPolarity new_polarity) override {
        polarity = new_polarity;
        return true;
    }
    bool setExternalNumber(const uint8_t e) override {
        if (e == proxy_pin_number) { return true; }
        if (proxy_pin_number > 0) { in_r[proxy_pin_number - 1]->setPin(nullptr); }
        proxy_pin_number = e;
        if (proxy_pin_number > 0) { in_r[proxy_pin_number - 1]->setPin(this); }
        return true;
    }
    const uint8_t getExternalNumber() override { return proxy_pin_number; }
    void setLockout(const uint16_t new_lockout) override { lockout_ms = new_lockout; }

    void pin_changed() {
        if (enabled == IO_DISABLED) { return; }
        if (lockout_timer.isSet() && !lockout_timer.isPast()) { return; }
        ioState pin_value = (ioState)level;
        ioState pin_value_corrected = (ioState)(pin_value ^ ((bool)polarity));  // correct for NO or NC mode
        if (lockout_ms > 0) { lockout_timer.set(lockout_ms); }
        edge = (pin_value_corrected == INPUT_ACTIVE) ? INPUT_EDGE_LEADING : INPUT_EDGE_TRAILING;
#ifdef G2_SIM_TRACES
        const bool ye = ytrace::entry_recording();  // homing and probing listen on the internal handlers
        if (ye) {
            trace::Line a;
            a.i((long)pin_value_corrected);
            a.i((long)edge);
            a.i((long)ext_pin_number);
            ytrace::begin_entry("din_internal", a.str());
        }
#endif
        const bool handled = din_handlers[INPUT_ACTION_INTERNAL].call(pin_value_corrected, edge, ext_pin_number);
#ifdef G2_SIM_TRACES
        if (ye) { ytrace::end_entry(handled ? "1" : "0"); }
#endif
        if (GPIO_NOT_HANDLED == handled) {
            din_handlers[action].call(pin_value_corrected, edge, ext_pin_number);
        }
        sr_request_status_report(SR_REQUEST_TIMED);
    }
};

struct HostDigitalOutput final : gpioDigitalOutput {
    ioEnabled enabled;
    ioPolarity polarity;
    uint8_t proxy_pin_number = 0;
    const uint8_t ext_pin_number;
    float level;  // the simulated raw pin level (0..1; PWM duty for PWM outputs)
    float _last_set_frequency = 0;

    HostDigitalOutput(const ioEnabled _enabled, const ioPolarity _polarity, const uint8_t _ext_pin_number,
                      const uint8_t _proxy_pin_number)
        : enabled{_enabled}, polarity{_polarity}, ext_pin_number{_ext_pin_number} {
        level = (polarity == IO_ACTIVE_LOW) ? 1.0f : 0.0f;  // kStartHigh / kStartLow on the board
        setExternalNumber(_proxy_pin_number);
    }

    ioEnabled getEnabled() override { return enabled; }
    bool setEnabled(const ioEnabled m) override {
        if (enabled == IO_UNAVAILABLE) { return false; }
        enabled = m;
        return true;
    }
    ioPolarity getPolarity() override { return polarity; }
    bool setPolarity(const ioPolarity new_polarity) override {
        polarity = new_polarity;
        return true;
    }
    float getValue() override {
        float value = level;
        return (getPolarity() == IO_ACTIVE_LOW) ? 1.0 - value : value;
    }
    bool setValue(const float v) override {
        float new_level = (getPolarity() == IO_ACTIVE_LOW) ? 1 - v : v;
        if (new_level != level) {
            level = new_level;
            record_output(ext_pin_number, level);
        }
        return true;
    }
    float getFrequency() override { return _last_set_frequency; }
    bool setFrequency(const float freq) override {
        _last_set_frequency = freq;
        return true;
    }
    bool setExternalNumber(const uint8_t e) override {
        if (e == proxy_pin_number) { return true; }
        if (proxy_pin_number > 0) { out_w[proxy_pin_number - 1]->setPin(nullptr); }
        proxy_pin_number = e;
        if (proxy_pin_number > 0) { out_w[proxy_pin_number - 1]->setPin(this); }
        return true;
    }
    const uint8_t getExternalNumber() override { return proxy_pin_number; }
};

struct HostAnalogInput final : gpioAnalogInput {
    ioEnabled enabled;
    AnalogInputType_t type;
    AnalogCircuit_t circuit;
    uint8_t proxy_pin_number = 0;
    float parameters[6] = {};

    HostAnalogInput(const ioEnabled _enabled, AnalogInputType_t _type, AnalogCircuit_t _circuit)
        : enabled{_enabled}, type{_type}, circuit{_circuit} {}

    ioEnabled getEnabled() override { return enabled; }
    bool setEnabled(const ioEnabled m) override {
        enabled = m;
        return true;
    }
    float getValue() override { return 0; }
    float getResistance() override { return -1; }
    AnalogInputType_t getType() override { return type; }
    bool setType(const AnalogInputType_t t) override {
        type = t;
        return true;
    }
    AnalogCircuit_t getCircuit() override { return circuit; }
    bool setCircuit(const AnalogCircuit_t c) override {
        circuit = c;
        return true;
    }
    float getParameter(const uint8_t p) override { return p < 6 ? parameters[p] : 0; }
    bool setParameter(const uint8_t p, const float v) override {
        if (p >= 6) { return false; }
        parameters[p] = v;
        return true;
    }
    bool setExternalNumber(const uint8_t e) override {
        proxy_pin_number = e;
        return true;
    }
    const uint8_t getExternalNumber() override { return proxy_pin_number; }
    void startSampling() override {}
};

#endif
