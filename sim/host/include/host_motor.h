// Adapted portions retain their original copyright and component-license notice below.
/*
 * trinamic/tmc2130.h - control over a Trinamic TMC2130 stepper motor driver
 * This file is part of the G2 project
 *
 * Copyright (c) 2016-2019 Alden S. Hart, Jr.
 * Copyright (c) 2016-2019 Robert Giseburt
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
 * host_motor.h - the g2core simulator's motor: a g2core Stepper that records instead of driving pins.
 *
 * stepper.cpp's DDA interrupt calls stepStart() on the tick a step is due and stepEnd() on the next tick;
 * setDirection() comes from the loader. The simulator writes these to the step timeline with the DDA tick
 * number (host/src/recorder.cpp).
 *
 * Power: the gQuintic board's drivers, copied exactly so the enable outputs behave as on the board.
 * - Motors 1-4 are Trinamic2130 (device/trinamic/tmc2130.h): the power state machine, the enable output
 *   (active low, starts off), setPowerMode, motionStopped, enableWithTimeout. Its periodicCheck() does no
 *   power processing, so no power-down timeout ever runs (finding 24).
 * - Motor 5 is StepDirHobbyServo (device/step_dir_hobbyservo): an enabled flag; power modes are ignored
 *   (the Stepper base class's setPowerMode does nothing and getPowerMode returns MOTOR_DISABLED).
 * Recorded: {"t":"pm","k","m","v"} for every setPowerMode call (v: the mode asked for),
 * {"t":"me","k","m","v"} for every enableWithTimeout call ($me; v: the timeout in ms),
 * {"t":"md","k","m"} for every disable that isn't part of setPowerMode ($md), and
 * {"t":"en","k","m","v"} whenever a motor's enable output changes (v: 1 = energized).
 */
#ifndef HOST_MOTOR_H_ONCE
#define HOST_MOTOR_H_ONCE

#include <stdint.h>

namespace rec {
void power_mode(uint8_t m, uint8_t mode);  // recorder.cpp
void enable(uint8_t m, bool on);
void power_call(uint8_t m, const char *kind, float value);  // "me" (with the timeout), "md"
}  // namespace rec

struct HostMotor final : Stepper {
    const uint8_t index;    // 0-based motor number
    uint8_t direction = 0;  // last direction set
    int32_t position = 0;   // net steps taken (+ for direction 0, as STEP_INITIAL_DIRECTION)

    // Trinamic2130 power (motors 1-4)
    enum stPowerState {
        MOTOR_OFF = 0,
        MOTOR_IDLE,
        MOTOR_RUNNING,
        MOTOR_POWER_TIMEOUT_START,
        MOTOR_POWER_TIMEOUT_COUNTDOWN
    } _power_state = MOTOR_OFF;
    stPowerMode _power_mode = MOTOR_DISABLED;
    Motate::Timeout _motor_activity_timeout;
    uint32_t _motor_activity_timeout_ms = 0;
    bool energized = false;  // the enable output: TMC2130 `_enable` (active low, kStartHigh), servo `_enabled`
    bool in_set_power_mode = false;  // a disable() from setPowerMode is not recorded as "md"

    explicit HostMotor(uint8_t i) : index(i) {}

    bool is_servo() const { return index == 4; }  // gQuintic motor 5: StepDirHobbyServo

    void set_energized(bool on) {
        if (on != energized) { rec::enable(index, on); }
        energized = on;
    }

    void setPowerMode(stPowerMode new_pm) override {
        rec::power_mode(index, (uint8_t)new_pm);
        if (is_servo()) { return; }  // Stepper base: does nothing
        _power_mode = new_pm;
        in_set_power_mode = true;
        if (_power_mode == MOTOR_ALWAYS_POWERED) {
            enable();
        } else if (_power_mode == MOTOR_DISABLED) {
            disable();
        }
        in_set_power_mode = false;
    }
    stPowerMode getPowerMode() override { return is_servo() ? MOTOR_DISABLED : _power_mode; }

    void enableWithTimeout(float timeout_ms) override {
        rec::power_call(index, "me", timeout_ms);
        if (is_servo()) {
            _enableImpl();  // Stepper base
            return;
        }
        if (_power_mode == MOTOR_DISABLED || _power_state == MOTOR_RUNNING) { return; }
        if (timeout_ms < 0.1) { timeout_ms = _motor_activity_timeout_ms; }
        _power_state = MOTOR_POWER_TIMEOUT_COUNTDOWN;
        if (_power_mode == MOTOR_POWERED_IN_CYCLE || _power_mode == MOTOR_POWER_REDUCED_WHEN_IDLE) {
            _motor_activity_timeout.set(timeout_ms);
        }
        set_energized(true);
    }

    void _enableImpl() override {
        if (is_servo()) {
            set_energized(true);
            return;
        }
        if (_power_mode == MOTOR_DISABLED || _power_state == MOTOR_RUNNING) { return; }
        set_energized(true);
        _power_state = MOTOR_RUNNING;
    }

    void _disableImpl() override {
        if (!in_set_power_mode) { rec::power_call(index, "md", 0); }
        if (is_servo()) {
            set_energized(false);
            return;
        }
        if (this->getPowerMode() == MOTOR_ALWAYS_POWERED) { return; }
        set_energized(false);
        _motor_activity_timeout.clear();
        _power_state = MOTOR_OFF;
    }

    void motionStopped() override {
        if (is_servo()) { return; }  // Stepper base
        if (_power_mode == MOTOR_POWERED_IN_CYCLE) {
            this->enable();
        } else if (_power_mode == MOTOR_POWER_REDUCED_WHEN_IDLE) {
            _power_state = MOTOR_POWER_TIMEOUT_START;
        } else if (_power_mode == MOTOR_POWERED_ONLY_WHEN_MOVING) {
            if (_power_state == MOTOR_RUNNING) { _power_state = MOTOR_POWER_TIMEOUT_START; }
        }
    }

    void setActivityTimeout(float idle_milliseconds) override {
        if (!is_servo()) { _motor_activity_timeout_ms = idle_milliseconds; }
    }

    // Trinamic2130::periodicCheck only schedules SPI register reads; no power processing (finding 24).
    void periodicCheck(bool) override {}

    void stepStart() override;
    void stepEnd() override {}
    void setDirection(uint8_t new_direction) override;
    void setMicrosteps(const uint16_t) override {}
    void setPowerLevels(float, float) override {}
};

#endif
