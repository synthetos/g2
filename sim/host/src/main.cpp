// Adapted portions from g2core/main.cpp retain their original notice.
/*
 * main.cpp - g2core - An embedded rs274/ngc CNC controller
 * This file is part of the g2core project.
 *
 * Copyright (c) 2010 - 2018 Alden S. Hart, Jr.
 * Copyright (c) 2013 - 2018 Robert Giseburt
 *
 * This file ("the software") is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License, version 2 as published by the
 * Free Software Foundation. You should have received a copy of the GNU General Public
 * License, version 2 along with the software.  If not, see <http://www.gnu.org/licenses/>.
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
 * main.cpp - the g2core simulator driver: runs one corpus program through g2core's real controller, planner,
 * executor and stepper on a simulated clock, and records what they produce (recorder.h).
 *
 *   g2core-sim <program.gcode> [--setup preamble.gcode] [--out file.jsonl] [--steps steps.txt] [--max-seconds N]
 *          [--trace-parser trace.jsonl]   (the parser's calls; see trace_parser.h)
 *          [--trace-cm trace.jsonl]       (the canonical machine's calls and state; see trace_cm.h)
 *          [--trace-planner trace.jsonl]  (the planner/exec unit's calls, with ticks; see trace_planner.h)
 *          [--trace-cycles trace.jsonl]   (the homing and probing cycles' calls; see trace_cycles.h)
 *          [--dump-config table.jsonl]    (write the config table after start-up and exit; config_dump.cpp)
 *          [--dump-status status.jsonl]   (write the status messages after start-up and exit; config_dump.cpp)
 *
 * --setup lines are delivered before the program's (the corpus uses it to enable axes, which
 * settings_default.h leaves disabled); the header names both files.
 *
 * Start-up follows g2core main.cpp setup(): services, a 400 ms wait (USB on the board), then machine and
 * startup inits. Then, like loop(), it calls g2core's real controller_run(), which never returns.
 *
 * Simulated time advances from inside that main loop: every controller pass first calls hardware_periodic()
 * (the board hook, first in _controller_HSM), and the host's hardware_periodic() calls sim_periodic(),
 * which advances MAIN_LOOP_TICKS DDA ticks (1/400 kHz each), doing what the board's interrupts do between
 * main-loop passes, in priority order:
 *   1. DDA timer interrupt, every tick while the timer runs (step pulses, segment loading);
 *   2. SysTick, every 400 ticks (1 ms: timeouts, dwells, spindle ramps);
 *   3. software interrupts the stepper requested: exec (prepare the next segment), then forward planning.
 * The run ends (exit) once the program is fully read and motion has been idle for IDLE_END_MS.
 */
#include "g2core.h"
#include "canonical_machine.h"
#include "config.h"
#include "controller.h"
#include "coolant.h"
#include "encoder.h"
#include "gcode_parser.h"
#include "persistence.h"
#include "planner.h"
#include "switches.h"
#include "recorder.h"
#include "meta_record.h"
#ifdef G2_SIM_TRACES
#include "trace_parser.h"
#include "trace_cm.h"
#include "trace_cycles.h"
#include "trace_planner.h"
#endif
#include "spindle.h"
#include "stepper.h"
#include "temperature.h"
#include "xio.h"

#include <cstdlib>
#include <initializer_list>
#include <cstring>

extern dda_timer_type dda_timer;
extern exec_timer_type exec_timer;
extern fwd_plan_timer_type fwd_plan_timer;

bool xio_host_load(const char *path);
bool xio_host_drained();

bool sim_in_irq = false;  // inside tick(): simulated interrupts (trace_planner.h)
uint32_t sim_end_ms = 0;  // ";@end <ms>" (xio_host.cpp): end the recording at this machine time

namespace {
constexpr uint32_t TICKS_PER_MS = FREQUENCY_DDA / 1000;
constexpr uint32_t MAIN_LOOP_TICKS = 4;  // DDA ticks per controller pass: a 100 kHz main loop
constexpr uint32_t IDLE_END_MS = 1000;
constexpr int HARNESS_VERSION = 1;

const char *program = nullptr;
FILE *out = nullptr, *steps = nullptr;
uint64_t max_ticks = 0;
uint32_t idle_ms = 0;
bool running = false;  // set once start-up is done and controller_run() takes over

/// One DDA tick of simulated time: what the board's interrupts do in that 2.5 us.
void tick() {
    sim_in_irq = true;
    rec::tick++;
    if (dda_timer.running) { dda_timer.interrupt(); }
    meta_record::observe();
    switches_update();  // simulated switches: input interrupts between ticks
    if (rec::tick % TICKS_PER_MS == 0) { Motate::SysTickTimer.tick(); }
    meta_record::observe();
    if (exec_timer.pending) { exec_timer.interrupt(); }
    meta_record::observe();
    if (fwd_plan_timer.pending) { fwd_plan_timer.interrupt(); }
    sim_in_irq = false;
}

[[noreturn]] void end_run(int code) {
#ifdef G2_SIM_TRACES
    ltrace::close();
    ytrace::close();
#endif
    rec::finish();
    meta_record::close();
    fflush(out);
    if (steps) { fflush(steps); }
    exit(code);
}

bool motion_idle() {
    return !st_runtime_isbusy() && !mp_has_runnable_buffer(mp) && mp_runtime_is_idle() &&
           cm->machine_state != MACHINE_CYCLE;
}

void usage() {
    fprintf(stderr, "usage: g2core-sim <program> [--setup file] [--out file] [--meta file] [--steps file] [--max-seconds N]\n"
                    "       [--dump-config file] [--dump-status file]\n"
#ifdef G2_SIM_TRACES
                    "       [--trace-parser file] [--trace-cm file] [--trace-planner file] [--trace-cycles file]\n"
#endif
                    );
    exit(2);
}
}  // namespace

/// End the run from outside main.cpp (a hard reset: board_hardware.cpp).
[[noreturn]] void sim_end_run(int code) { end_run(code); }

/// One DDA tick from inside a main-loop busy-wait (spin_waits.cpp): the interrupts run while the main loop spins.
void sim_spin_tick() {
    if (!running) { return; }
    meta_record::observe();
    meta_record::poll();
    tick();
    if (rec::tick >= max_ticks) {
        fprintf(stderr, "g2core-sim: %s did not finish within the machine-time limit (in a busy-wait)\n", program);
        end_run(1);
    }
}

/// Called once per controller pass (host hardware_periodic): advance simulated time, end the run when done.
void sim_periodic() {
    if (!running) { return; }
    meta_record::observe();
    meta_record::poll();
    for (uint32_t i = 0; i < MAIN_LOOP_TICKS; i++) {
        tick();
        if (rec::tick % TICKS_PER_MS == 0) {
            idle_ms = (xio_host_drained() && motion_idle()) ? idle_ms + 1 : 0;
            if (idle_ms >= IDLE_END_MS) { end_run(0); }
            if (sim_end_ms && rec::tick >= (uint64_t)sim_end_ms * TICKS_PER_MS) { end_run(0); }
        }
    }
    if (rec::tick >= max_ticks) {
        fprintf(stderr, "g2core-sim: %s did not finish within the machine-time limit\n", program);
        end_run(1);
    }
}

int main(int argc, char **argv) {
    const char *out_path = nullptr, *steps_path = nullptr, *setup_path = nullptr, *ptrace_path = nullptr,
               *ctrace_path = nullptr, *ltrace_path = nullptr;
    const char *ytrace_path = nullptr, *meta_path = nullptr;
    const char *dump_config_path = nullptr;  // --dump-config: write the config table after start-up and exit
    const char *dump_status_path = nullptr;  // --dump-status: write the status messages after start-up and exit
    uint32_t max_seconds = 600;
    for (int i = 1; i < argc; i++) {
        if (!strcmp(argv[i], "--setup") && i + 1 < argc) {
            setup_path = argv[++i];
        } else if (!strcmp(argv[i], "--out") && i + 1 < argc) {
            out_path = argv[++i];
        } else if (!strcmp(argv[i], "--meta") && i + 1 < argc) {
            meta_path = argv[++i];
        } else if (!strcmp(argv[i], "--steps") && i + 1 < argc) {
            steps_path = argv[++i];
        } else if (!strcmp(argv[i], "--trace-planner") && i + 1 < argc) {
            ltrace_path = argv[++i];
        } else if (!strcmp(argv[i], "--trace-cycles") && i + 1 < argc) {
            ytrace_path = argv[++i];
        } else if (!strcmp(argv[i], "--dump-config") && i + 1 < argc) {
            dump_config_path = argv[++i];
        } else if (!strcmp(argv[i], "--dump-status") && i + 1 < argc) {
            dump_status_path = argv[++i];
        } else if (!strcmp(argv[i], "--trace-cm") && i + 1 < argc) {
            ctrace_path = argv[++i];
        } else if (!strcmp(argv[i], "--trace-parser") && i + 1 < argc) {
            ptrace_path = argv[++i];
        } else if (!strcmp(argv[i], "--max-seconds") && i + 1 < argc) {
            max_seconds = (uint32_t)atoi(argv[++i]);
        } else if (argv[i][0] != '-' && !program) {
            program = argv[i];
        } else {
            usage();
        }
    }
    if (!program) { usage(); }
#ifndef G2_SIM_TRACES
    if (ptrace_path || ctrace_path || ltrace_path || ytrace_path) {
        fprintf(stderr, "g2core-sim: seam traces require make -C sim traces and sim/build-traces/g2core-sim\n");
        return 2;
    }
#endif
    for (const char *path : {setup_path, program}) {
        if (path && !xio_host_load(path)) {
            fprintf(stderr, "g2core-sim: cannot read %s\n", path);
            return 2;
        }
    }
    out = out_path ? fopen(out_path, "w") : stdout;
    steps = steps_path ? fopen(steps_path, "w") : nullptr;
    if (!out || (steps_path && !steps)) {
        fprintf(stderr, "g2core-sim: cannot open output\n");
        return 2;
    }
    rec::open(out, steps);
    if (meta_path) {
        if (out_path && !strcmp(meta_path, out_path)) {
            fprintf(stderr, "g2core-sim: --meta must differ from --out\n");
            return 2;
        }
        FILE *meta = fopen(meta_path, "w");
        if (!meta) {
            fprintf(stderr, "g2core-sim: cannot open metadata sidecar %s\n", meta_path);
            return 2;
        }
        meta_record::open(meta);
    }
#ifdef G2_SIM_TRACES
    if (ptrace_path) {
        FILE *pt = fopen(ptrace_path, "w");
        if (!pt) {
            fprintf(stderr, "g2core-sim: cannot open %s\n", ptrace_path);
            return 2;
        }
        ptrace::open(pt);
    }
    if (ytrace_path) {
        FILE *yt = fopen(ytrace_path, "w");
        if (!yt) {
            fprintf(stderr, "g2core-sim: cannot open %s\n", ytrace_path);
            return 2;
        }
        ytrace::open(yt);
    }
    if (ctrace_path) {
        FILE *ct = fopen(ctrace_path, "w");
        if (!ct) {
            fprintf(stderr, "g2core-sim: cannot open %s\n", ctrace_path);
            return 2;
        }
        ctrace::open(ct);
    }
    if (ltrace_path) {
        FILE *lt = fopen(ltrace_path, "w");
        if (!lt) {
            fprintf(stderr, "g2core-sim: cannot open %s\n", ltrace_path);
            return 2;
        }
        ltrace::open(lt);
    }
#endif
    auto base = [](const char *p) { return p ? (strrchr(p, '/') ? strrchr(p, '/') + 1 : p) : ""; };
    char header[512];
    snprintf(header, sizeof(header),
             "{\"t\":\"header\",\"harness\":%d,\"board\":\"gquintic-g\",\"settings\":\"settings_default.h\","
             "\"dda_hz\":%lu,\"setup\":\"%s\",\"program\":\"%s\"}",
             HARNESS_VERSION, (unsigned long)FREQUENCY_DDA, base(setup_path), base(program));
    rec::raw(header);

    // setup(): application_init_services()
    hardware_init();
    persistence_init();
    xio_init();
    while (Motate::SysTickTimer.getValue() < 400) { Motate::SysTickTimer.tick(); }  // "delay 400 ms for USB"
    rec::tick = (uint64_t)Motate::SysTickTimer.getValue() * TICKS_PER_MS;

    // application_init_machine()
    cm = &cm1;
    cm->machine_state = MACHINE_INITIALIZING;
    canonical_machine_inits();
    stepper_init();
    encoder_init();
    gpio_init();

    // application_init_startup()
    controller_init();
    config_init();
    canonical_machine_reset(&cm1);
    gcode_parser_init();
    spindle_init();
    spindle_reset();
    coolant_init();
    coolant_reset();
    temperature_init();
    gpio_reset();

    if (dump_status_path) {  // the status messages (config_dump.cpp), then stop
        void sim_dump_status(FILE * f);
        FILE *f = fopen(dump_status_path, "w");
        if (!f) { return 2; }
        sim_dump_status(f);
        fclose(f);
        return 0;
    }
    if (dump_config_path) {  // the config table as built (config_dump.cpp), then stop
        void sim_dump_config(FILE * f);
        FILE *f = fopen(dump_config_path, "w");
        if (!f) { return 2; }
        sim_dump_config(f);
        fclose(f);
        return 0;
    }

    meta_record::ready();

    // loop()
    max_ticks = (uint64_t)max_seconds * 1000 * TICKS_PER_MS;
    running = true;
    controller_run();  // g2core's main loop; never returns (sim_periodic ends the run)
}
