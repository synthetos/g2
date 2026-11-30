/*
 * MotateTimers.h - host stand-in (g2core simulator). What g2core's motion and stepper code use, with the same
 * logic as Motate/MotateProject/motate/Atmel_sam_common/SamTimers.h, but driven by the harness instead of
 * hardware interrupts:
 * - SysTickTimer: a simulated millisecond clock; tick() does what the SysTick ISR does (count, run events);
 * - SysTickEvent / registerEvent / unregisterEvent: as Motate, except for a fix to registerEvent (see there);
 * - TimerChannel: records start/stop and software-triggered interrupts; the harness calls interrupt();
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

/// The board system tick. Only moves when the harness calls tick().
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
/// the board waits 400 ms before init, and so does the harness).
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

/// A hardware timer channel. g2core defines interrupt() (stepper.cpp); the harness calls it.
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
