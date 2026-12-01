// Adapted portions from g2core/board/gquintic/board_gpio.cpp retain their original notice.
/*
 * gpio.cpp - digital IO handling functions
 * This file is part of the g2core project
 *
 * Copyright (c) 2015 - 2107 Alden S. Hart, Jr.
 * Copyright (c) 2015 - 2017 Robert Giseburt
 *
 * This file ("the software") is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License, version 2 as published by the
 * Free Software Foundation. You should have received a copy of the GNU General Public
 * License, version 2 along with the software. If not, see <http://www.gnu.org/licenses/>.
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
 * board_gpio.cpp - host board pins (g2core simulator), mirroring board/gquintic/board_gpio.cpp (revision D) with
 * the simulated pins of host_gpio.h. Constructor arguments are the board file's.
 */
#include "g2core.h"
#include "gpio.h"

HostDigitalInput din1{DI1_ENABLED, DI1_POLARITY, 1, DI1_EXTERNAL_NUMBER};
HostDigitalInput din2{DI2_ENABLED, DI2_POLARITY, 2, DI2_EXTERNAL_NUMBER};
HostDigitalInput din3{DI3_ENABLED, DI3_POLARITY, 3, DI3_EXTERNAL_NUMBER};
HostDigitalInput din4{DI4_ENABLED, DI4_POLARITY, 4, DI4_EXTERNAL_NUMBER};
HostDigitalInput din5{DI5_ENABLED, DI5_POLARITY, 5, DI5_EXTERNAL_NUMBER};
HostDigitalInput din6{DI6_ENABLED, DI6_POLARITY, 6, DI6_EXTERNAL_NUMBER};
HostDigitalInput din7{DI7_ENABLED, DI7_POLARITY, 7, DI7_EXTERNAL_NUMBER};
HostDigitalInput din8{DI8_ENABLED, DI8_POLARITY, 8, DI8_EXTERNAL_NUMBER};
HostDigitalInput din9{DI9_ENABLED, DI9_POLARITY, 9, DI9_EXTERNAL_NUMBER};
HostDigitalInput din10{DI10_ENABLED, DI10_POLARITY, 10, DI10_EXTERNAL_NUMBER};

// Upstream lists only nine of the ten inputs here (din10 is missing, so d_in[9] is null). Kept as is, so the
// harness behaves like the firmware; noted in docs/simulator.md.
gpioDigitalInput* const d_in[] = {&din1, &din2, &din3, &din4, &din5, &din6, &din7, &din8, &din9};

HostDigitalOutput dout1{DO1_ENABLED, DO1_POLARITY, 1, DO1_EXTERNAL_NUMBER};
HostDigitalOutput dout2{DO2_ENABLED, DO2_POLARITY, 2, DO2_EXTERNAL_NUMBER};
HostDigitalOutput dout3{DO3_ENABLED, DO3_POLARITY, 3, DO3_EXTERNAL_NUMBER};
HostDigitalOutput dout4{DO4_ENABLED, DO4_POLARITY, 4, DO4_EXTERNAL_NUMBER};
HostDigitalOutput dout5{DO5_ENABLED, DO5_POLARITY, 5, DO5_EXTERNAL_NUMBER};
HostDigitalOutput dout6{DO6_ENABLED, DO6_POLARITY, 6, DO6_EXTERNAL_NUMBER};
HostDigitalOutput dout7{DO7_ENABLED, DO7_POLARITY, 7, DO7_EXTERNAL_NUMBER};
HostDigitalOutput dout8{DO8_ENABLED, DO8_POLARITY, 8, DO8_EXTERNAL_NUMBER};
HostDigitalOutput dout9{DO9_ENABLED, DO9_POLARITY, 9, DO9_EXTERNAL_NUMBER};
HostDigitalOutput dout10{DO10_ENABLED, DO10_POLARITY, 10, DO10_EXTERNAL_NUMBER};
HostDigitalOutput dout11{DO11_ENABLED, DO11_POLARITY, 11, DO11_EXTERNAL_NUMBER};
HostDigitalOutput dout12{DO12_ENABLED, DO12_POLARITY, 12, DO12_EXTERNAL_NUMBER};
HostDigitalOutput dout13{DO13_ENABLED, DO13_POLARITY, 13, DO13_EXTERNAL_NUMBER};
gpioDigitalOutput* const d_out[] = {&dout1, &dout2, &dout3,  &dout4,  &dout5,  &dout6, &dout7,
                                    &dout8, &dout9, &dout10, &dout11, &dout12, &dout13};

HostAnalogInput ai1{AI1_ENABLED, AI1_TYPE, AI1_CIRCUIT};
HostAnalogInput ai2{AI2_ENABLED, AI2_TYPE, AI2_CIRCUIT};
HostAnalogInput ai3{AI3_ENABLED, AI3_TYPE, AI3_CIRCUIT};
HostAnalogInput ai4{AI4_ENABLED, AI4_TYPE, AI4_CIRCUIT};
gpioAnalogInput* const a_in[] = {&ai1, &ai2, &ai3, &ai4};

void outputs_reset(void) {}  // as the board: nothing to do
void inputs_reset(void) {}   // the board starts analog sampling here; the simulator has no analog inputs
