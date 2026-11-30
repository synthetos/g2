// SPDX-License-Identifier: GPL-2.0-only
/*
 * hardware.h - host stand-in for board/gquintic/hardware.h (BOARD=gquintic-g) in the g2core simulator.
 *
 * Same constants as the real header for gquintic-g (revision D pinout, no servo, no laser), without the Motate
 * pin, SPI and timer objects. scripts/check_hardware_constants.py compares these values with the real file.
 */
// The Motate stand-ins first: the firmware build reaches Motate before config.h pulls in report.h etc.
#include "MotatePins.h"
#include "config.h"
#include "settings.h"
#include "error.h"

#ifndef HARDWARE_H_ONCE
#define HARDWARE_H_ONCE

#define G2CORE_HARDWARE_PLATFORM    "gQuintic"
#define G2CORE_HARDWARE_VERSION     "D"

#define TOOLS 5                     // number of entries in tool table (index starts at 1)
#define HAS_HOBBY_SERVO_MOTOR 0
#define HAS_PRESSURE 0
#define HAS_LASER 0

#define MOTORS      5               // revision D, no servo, no laser
#define PWMS        2
#define AXES        6

#define MILLISECONDS_PER_TICK 1
#define SYS_ID_DIGITS 16
#define SYS_ID_LEN 40

#define FREQUENCY_DDA   400000UL
#define FREQUENCY_DWELL 1000UL
#define MIN_SEGMENT_MS  ((float)0.5)

using Motate::OutputPin;   // as the real hardware.h
using Motate::pin_number;
using Motate::TimerChannel;

static OutputPin<Motate::kLED_USBRXPinNumber> IndicatorLed;  // as the real hardware.h (no pin here)

typedef TimerChannel<9, 0> dda_timer_type;        // stepper pulse generation in stepper.cpp
typedef TimerChannel<10, 0> exec_timer_type;      // request exec timer in stepper.cpp
typedef TimerChannel<11, 0> fwd_plan_timer_type;  // request forward planner in stepper.cpp

const configSubtable *const getSysConfig_3();
void hardware_init(void);
stat_t hardware_periodic();
void hw_hard_reset(void);
stat_t hw_flash(nvObj_t *nv);
stat_t hw_get_fb(nvObj_t *nv);
stat_t hw_get_fv(nvObj_t *nv);
stat_t hw_get_hp(nvObj_t *nv);
stat_t hw_get_hv(nvObj_t *nv);
stat_t hw_get_fbs(nvObj_t *nv);
stat_t hw_get_fbc(nvObj_t *nv);
stat_t hw_get_id(nvObj_t *nv);

#ifdef __TEXT_MODE
    void hw_print_fb(nvObj_t *nv);
    void hw_print_fv(nvObj_t *nv);
    void hw_print_fbs(nvObj_t *nv);
    void hw_print_fbc(nvObj_t *nv);
    void hw_print_hp(nvObj_t *nv);
    void hw_print_hv(nvObj_t *nv);
    void hw_print_id(nvObj_t *nv);
#else
    #define hw_print_fb tx_print_stub
    #define hw_print_fv tx_print_stub
    #define hw_print_fbs tx_print_stub
    #define hw_print_fbc tx_print_stub
    #define hw_print_hp tx_print_stub
    #define hw_print_hv tx_print_stub
    #define hw_print_id tx_print_stub
#endif

#endif // HARDWARE_H_ONCE
