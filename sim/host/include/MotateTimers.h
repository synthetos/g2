// Adapted portions retain their original copyright and component-license notice below.
/*
 utility/SamTimers.h - Library for the Motate system
 http://github.com/synthetos/motate/

 Copyright (c) 2013 - 2016 Robert Giseburt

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
 * MotateTimers.h - host stand-in (g2core simulator). What g2core's motion and stepper code use, with the same
 * logic as Motate/MotateProject/motate/Atmel_sam_common/SamTimers.h, but driven by the simulator instead of
 * hardware interrupts:
 * - SysTickTimer: a simulated millisecond clock; tick() does what the SysTick ISR does (count, run events);
 * - SysTickEvent / registerEvent / unregisterEvent: as Motate, except for a fix to registerEvent (see there);
 * - TimerChannel: records start/stop and software-triggered interrupts; the simulator calls interrupt();
 * - Timeout, delay.
 */
#ifndef MOTATETIMERS_H_ONCE
#define MOTATETIMERS_H_ONCE

#include <stdint.h>
#include <functional>

namespace Motate {

/// Interrupt options shared by timers and pins (values only need to be distinct on the host).
enum InterruptOptions : uint32_t {
    kInterruptOnOverflow = 1 << 0,
    kInterruptOnSoftwareTrigger = 1 << 1,
    kInterruptPriorityHighest = 1 << 8,
    kInterruptPriorityHigh = 1 << 9,
    kInterruptPriorityMedium = 1 << 10,
    kInterruptPriorityLow = 1 << 11,
    kInterruptPriorityLowest = 1 << 12,
};

enum TimerMode { kTimerUpToMatch = 0 };

struct SysTickEvent {
    const std::function<void(void)> callback;
    SysTickEvent *next;
};

/// The board system tick. Only moves when the simulator calls tick().
struct HostSysTick {
    uint32_t now_ms = 0;
    SysTickEvent *firstEvent = nullptr;

    uint32_t getValue() { return now_ms; }

    /// As Motate, with one deliberate fix. Motate's version leaves new_event->next unchanged when the list is
    /// empty, so an event that was once ahead of another (e.g. the spindle ramp ahead of the dwell) re-enters
    /// with a stale link to it: the unregistered dwell callback then runs with its counter at 0, wraps it to
    /// 4294967295, and motion stops for ~49 days (M3, G4 P1, ... M3). Found by the g2core simulator on
    /// TinyG2 test_007_Mcodes; see docs/simulator.md, "g2core findings".
    void registerEvent(SysTickEvent *new_event) {
        if (firstEvent == nullptr) {
            firstEvent = new_event;
            new_event->next = nullptr;  // the fix
            return;
        }
        SysTickEvent *event = firstEvent;
        if (new_event == event) { return; }
        while (event->next != nullptr) {
            event = event->next;
            if (new_event == event) { return; }
        }
        event->next = new_event;
        new_event->next = nullptr;
    }

    void unregisterEvent(SysTickEvent *new_event) {
        if (firstEvent == new_event) {
            firstEvent = firstEvent->next;
            return;
        }
        SysTickEvent *event = firstEvent;
        while (event != nullptr && event->next != nullptr) {
            if (event->next == new_event) {
                event->next = event->next->next;
                return;
            }
            event = event->next;
        }
    }

    /// One millisecond: what the SysTick interrupt does on the board.
    void tick() {
        now_ms++;
        for (SysTickEvent *event = firstEvent; event != nullptr; event = event->next) {
            event->callback();
        }
    }
};
extern HostSysTick SysTickTimer;

/// Busy-wait on the board. The host has no concurrent clock, so waiting would never end: advance it instead.
inline void delay(uint32_t ms) {
    for (uint32_t i = 0; i < ms; i++) { SysTickTimer.tick(); }
}

/// Same logic as SamTimers.h: start_ == 0 means "not set" (so a Timeout set at tick 0 reads as unset there too;
/// the board waits 400 ms before init, and so does the simulator).
struct Timeout {
    uint32_t start_ = 0, delay_ = 0;

    bool isSet() { return start_ > 0; }

    bool isPast() {
        if (!isSet()) {
            return false;
        }
        return (SysTickTimer.getValue() - start_) > delay_;
    }

    void set(uint32_t delay, bool only_if_lower = false) {
        if (only_if_lower && (delay_ - (SysTickTimer.getValue() - start_) <= delay)) {
            return;  // we would extend the timer
        }
        start_ = SysTickTimer.getValue();
        delay_ = delay;
    }

    void clear() {
        start_ = 0;
        delay_ = 0;
    }
};

/// A hardware timer channel. g2core defines interrupt() (stepper.cpp); the simulator calls it.
template <uint8_t timerNum, uint8_t channelNum>
struct TimerChannel {
    bool running = false;
    bool pending = false;
    uint32_t frequency = 0;

    TimerChannel() {}
    TimerChannel(TimerMode, uint32_t freq) : frequency(freq) {}
    void setInterrupts(uint32_t) {}
    void start() { running = true; }
    void stop() { running = false; }
    void setInterruptPending() { pending = true; }
    uint32_t getInterruptCause() {
        pending = false;
        return 0;
    }
    void interrupt();
};

}  // namespace Motate

#endif
