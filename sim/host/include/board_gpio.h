// Adapted portions from g2core/board/gquintic/board_gpio.h retain their original notice.
/*
 * gpio.h - Digital IO  handling functions
 * This file is part of the g2core project
 *
 * Copyright (c) 2015 - 2017 Alden S. Hart, Jr.
 * Copyright (c) 2015 - 2017 Robert Giseburt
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
 * board_gpio.h - host stand-in (g2core simulator) for board/gquintic/board_gpio.h (revision D, as gquintic-g).
 *
 * The board declares concrete pin objects (IRQ pins, PWM outputs, ADC inputs); on the host they are the
 * simulated pins in host_gpio.h. Channel counts and the per-pin defaults below are the board file's.
 */
#ifndef BOARD_GPIO_H_ONCE
#define BOARD_GPIO_H_ONCE

#include "host_gpio.h"

#define INPUT_LOCKOUT_MS 10  // milliseconds to go dead after input firing

#define D_IN_CHANNELS 10
extern HostDigitalInput din1, din2, din3, din4, din5, din6, din7, din8, din9, din10;
extern gpioDigitalInput* const d_in[D_IN_CHANNELS];

#define D_OUT_CHANNELS 13
extern HostDigitalOutput dout1, dout2, dout3, dout4, dout5, dout6, dout7, dout8, dout9, dout10, dout11, dout12,
    dout13;
extern gpioDigitalOutput* const d_out[D_OUT_CHANNELS];

#define A_IN_CHANNELS 4
#ifndef AI1_ENABLED
#define AI1_ENABLED IO_ENABLED
#endif
#ifndef AI1_TYPE
#define AI1_TYPE gpioAnalogInput::AIN_TYPE_INTERNAL
#endif
#ifndef AI1_CIRCUIT
#define AI1_CIRCUIT gpioAnalogInput::AIN_CIRCUIT_CC_INV_OPAMP
#endif
#ifndef AI2_ENABLED
#define AI2_ENABLED IO_ENABLED
#endif
#ifndef AI2_TYPE
#define AI2_TYPE gpioAnalogInput::AIN_TYPE_INTERNAL
#endif
#ifndef AI2_CIRCUIT
#define AI2_CIRCUIT gpioAnalogInput::AIN_CIRCUIT_CC_INV_OPAMP
#endif
#ifndef AI3_ENABLED
#define AI3_ENABLED IO_ENABLED
#endif
#ifndef AI3_TYPE
#define AI3_TYPE gpioAnalogInput::AIN_TYPE_INTERNAL
#endif
#ifndef AI3_CIRCUIT
#define AI3_CIRCUIT gpioAnalogInput::AIN_CIRCUIT_INV_OPAMP
#endif
#ifndef AI4_ENABLED
#define AI4_ENABLED IO_ENABLED
#endif
#ifndef AI4_TYPE
#define AI4_TYPE gpioAnalogInput::AIN_TYPE_INTERNAL
#endif
#ifndef AI4_CIRCUIT
#define AI4_CIRCUIT gpioAnalogInput::AIN_CIRCUIT_INV_OPAMP
#endif
extern HostAnalogInput ai1, ai2, ai3, ai4;
extern gpioAnalogInput* const a_in[A_IN_CHANNELS];

#endif
