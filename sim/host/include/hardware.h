// Adapted portions from g2core/board/gquintic/hardware.h retain their original notice.
/*
 * hardware.h - system hardware configuration
 * For: /board/gQuintic
 * THIS FILE IS HARDWARE PLATFORM SPECIFIC - ARM version
 *
 * This file is part of the g2core project
 *
 * Copyright (c) 2013 - 2019 Alden S. Hart, Jr.
 * Copyright (c) 2013 - 2019 Robert Giseburt
 *
 * This file ("the software") is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License, version 2 as published by the
 * Free Software Foundation. You should have received a copy of the GNU General Public
 * License, version 2 along with the software.  If not, see <http://www.gnu.org/licenses/> .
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
