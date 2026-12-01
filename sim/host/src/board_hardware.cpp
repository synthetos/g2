// Adapted portions from g2core/board/gquintic/0_hardware.cpp retain their original notice.
/*
 * hardware.cpp - general hardware support functions
 * For: /board/gQuintic
 * This file is part of the g2core project
 *
 * Copyright (c) 2010 - 2015 Alden S. Hart, Jr.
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
 * board_hardware.cpp - host board (g2core simulator), derived from board/gquintic/0_hardware.cpp for gquintic-g
 * (no laser, no pressure sensor). The spindle is g2core's real ESCSpindle on the board's default outputs;
 * the SPI/I2C buses, external clock and unique-ID hardware are left out.
 */
#include "g2core.h"
#include "config.h"
#include "controller.h"
#include "hardware.h"
#include "safety_manager.h"
#include "settings.h"
#include "spindle.h"
#include "text_parser.h"

#include <cstdlib>
#include <cstdio>

SafetyManager sm{};
SafetyManager *safety_manager = &sm;

// Same defaults as the board file (it warns that settings should define them).
#ifndef SPINDLE_ENABLE_OUTPUT_NUMBER
#define SPINDLE_ENABLE_OUTPUT_NUMBER 4
#endif
#ifndef SPINDLE_DIRECTION_OUTPUT_NUMBER
#define SPINDLE_DIRECTION_OUTPUT_NUMBER 5
#endif
#ifndef SPINDLE_PWM_NUMBER
#define SPINDLE_PWM_NUMBER 6
#endif
#ifndef SPINDLE_SPEED_CHANGE_PER_MS
#define SPINDLE_SPEED_CHANGE_PER_MS 5
#endif

#include "esc_spindle.h"
ESCSpindle esc_spindle{SPINDLE_PWM_NUMBER, SPINDLE_ENABLE_OUTPUT_NUMBER, SPINDLE_DIRECTION_OUTPUT_NUMBER,
                       SPINDLE_SPEED_CHANGE_PER_MS};

ToolHead *toolhead_for_tool(uint8_t) { return &esc_spindle; }

void hardware_init() {
    esc_spindle.init();
    spindle_set_toolhead(toolhead_for_tool(1));
}

void sim_periodic();  // host/src/main.cpp

/// First call of every controller pass. The board polls sensors here (TEMPERATURE_OUTPUT_ON and HAS_PRESSURE
/// are off for gquintic-g, so it does nothing); the simulator advances simulated time here.
stat_t hardware_periodic() {
    sim_periodic();
    return STAT_OK;
}

[[noreturn]] void sim_end_run(int code);  // main.cpp

// A hard reset ends the recording as the end of a program does: the end record is written (deviation: the
// firmware would restart; nothing after the reset is part of the program's behaviour).
void hw_hard_reset(void) {
    fprintf(stderr, "g2core-sim: firmware requested a hard reset\n");
    sim_end_run(0);
}

stat_t hw_get_fb(nvObj_t *nv) { return (get_float(nv, cs.fw_build)); }
stat_t hw_get_fv(nvObj_t *nv) { return (get_float(nv, cs.fw_version)); }
stat_t hw_get_hp(nvObj_t *nv) { return (get_string(nv, G2CORE_HARDWARE_PLATFORM)); }
stat_t hw_get_hv(nvObj_t *nv) { return (get_string(nv, G2CORE_HARDWARE_VERSION)); }
stat_t hw_get_fbs(nvObj_t *nv) { return (get_string(nv, G2CORE_FIRMWARE_BUILD_STRING)); }

stat_t hw_get_fbc(nvObj_t *nv) {
    nv->valuetype = TYPE_STRING;
#define settings_file_string1(s) #s
#define settings_file_string2(s) settings_file_string1(s)
    ritorno(nv_copy_string(nv, settings_file_string2(SETTINGS_FILE)));
#undef settings_file_string1
#undef settings_file_string2
    return (STAT_OK);
}

stat_t hw_get_id(nvObj_t *nv) {  // the board reads the chip's unique ID; the host has a fixed one
    nv->valuetype = TYPE_STRING;
    ritorno(nv_copy_string(nv, "G2CORE-SIM"));
    return (STAT_OK);
}

stat_t hw_flash(nvObj_t *) { return (STAT_OK); }  // no flash loader on the host

constexpr cfgSubtableFromStaticArray sys_config_3{};  // the board's stub for !HAS_LASER && !HAS_PRESSURE
const configSubtable *const getSysConfig_3() { return &sys_config_3; }

#ifdef __TEXT_MODE
static const char fmt_fb[] = "[fb]  firmware build%18.2f\n";
static const char fmt_fv[] = "[fv]  firmware version%16.2f\n";
static const char fmt_fbs[] = "[fbs] firmware build%34s\n";
static const char fmt_fbc[] = "[fbc] firmware config%33s\n";
static const char fmt_hp[] = "[hp]  hardware platform%15s\n";
static const char fmt_hv[] = "[hv]  hardware version%13s\n";
static const char fmt_id[] = "[id]  g2core ID%37s\n";
void hw_print_fb(nvObj_t *nv) { text_print(nv, fmt_fb); }
void hw_print_fv(nvObj_t *nv) { text_print(nv, fmt_fv); }
void hw_print_fbs(nvObj_t *nv) { text_print(nv, fmt_fbs); }
void hw_print_fbc(nvObj_t *nv) { text_print(nv, fmt_fbc); }
void hw_print_hp(nvObj_t *nv) { text_print(nv, fmt_hp); }
void hw_print_hv(nvObj_t *nv) { text_print(nv, fmt_hv); }
void hw_print_id(nvObj_t *nv) { text_print(nv, fmt_id); }
#endif
