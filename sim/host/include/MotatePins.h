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
