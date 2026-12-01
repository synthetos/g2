// Adapted portions retain their original copyright and component-license notice below.
/*
  MotatePins.hpp - Library for the Motate system
  http://github.com/synthetos/motate/

  Copyright (c) 2013 Robert Giseburt

	This file is part of the Motate Library.

	This file ("the software") is free software: you can redistribute it and/or modify
	it under the terms of the GNU General Public License, version 2 as published by the
	Free Software Foundation. You should have received a copy of the GNU General Public
	License, version 2 along with the software. If not, see <http://www.gnu.org/licenses/>.

	As a special exception, you may use this file as part of a software library without
	restriction. Specifically, if other files instantiate templates or use macros or
	inline functions from this file, or you compile this file and link it with  other
	files to produce an executable, this file does not by itself cause the resulting
	executable to be covered by the GNU General Public License. This exception does not
	however invalidate any other reasons why the executable file might be covered by the
	GNU General Public License.

	THE SOFTWARE IS DISTRIBUTED IN THE HOPE THAT IT WILL BE USEFUL, BUT WITHOUT ANY
	WARRANTY OF ANY KIND, EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES
	OF MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT
	SHALL THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
	LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM, OUT OF
	OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE SOFTWARE.
*/
// New adaptation work:
// Copyright (c) 2026 Riley Porter


/*
 * MotatePins.h - host stand-in (g2core simulator). The pin option constants gpio.h names; there are no pins.
 */
#ifndef MOTATEPINS_H_ONCE
#define MOTATEPINS_H_ONCE

#include <stdint.h>
#include <functional>  // the real MotatePins.h brings these in, and gpio.h relies on it
#include <utility>

#include "MotateTimers.h"     // likewise: gpio.h and report.h use Motate::Timeout
#include "MotateUtilities.h"  // likewise: planner.h uses HOT_DATA without including it

namespace Motate {
typedef int16_t pin_number;
enum PinOptions : uint16_t {
    kNormal = 0,
    kPullUp = 1 << 0,
    kDebounce = 1 << 1,
    kStartHigh = 1 << 2,
    kStartLow = 1 << 3,
    kPinInterruptOnChange = 1 << 4,  // kInterruptPriority* are in MotateTimers.h, shared with timers
};

// Debug pins plan_line.cpp declares (main.cpp defines them on the board; host/src/board_stubs.cpp here).
constexpr pin_number kDebug1_PinNumber = -1;
constexpr pin_number kDebug2_PinNumber = -1;
constexpr pin_number kDebug3_PinNumber = -1;
constexpr pin_number kOutputSAFE_PinNumber = -1;
constexpr pin_number kLED_USBRXPinNumber = -1;    // the indicator LED in hardware.h  // controller.cpp toggles it as a heartbeat

/// An output pin that does nothing (profiling/debug pins on the board).
template <pin_number N>
struct OutputPin {
    OutputPin() {}  // user-provided, like a real pin (also keeps unused static pins from warning)
    template <typename... T>
    explicit OutputPin(T...) {}
    void set() {}
    void clear() {}
    void toggle() {}
    void write(bool) {}
    operator bool() const { return false; }
};
}  // namespace Motate

#endif
