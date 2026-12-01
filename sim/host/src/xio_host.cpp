// Adapted portions retain their original copyright and component-license notice below.
/*
 * xio.cpp - extended IO functions
 * This file is part of the g2core project
 *
 * Copyright (c) 2013 - 2018 Alden S. Hart Jr.
 * Copyright (c) 2013 - 2018 Robert Giseburt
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
 * xio_host.cpp - host stand-in for xio.cpp (g2core simulator): the "serial port" between g2core and a host.
 *
 * Input is a corpus program, delivered like a host that has sent the whole file:
 * - lines are read in file order; a data read (DEV_IS_DATA) takes the next line;
 * - a control-only read (DEV_IS_CTRL) takes the next line only if it is a control line, classified as xio.cpp
 *   does: a single !, ~, ENQ, ^X, ^D (or % while a hold is active) at the start of a line, or any line
 *   starting with '{';
 * - ";@<ms> <text>" injects <text> at simulated time <ms>, ahead of everything else (a feedhold mid-move);
 * - ";@switch <input> <axis> <op> <value>" adds a simulated switch (switches.h);
 * - ";@end <ms>" ends the recording at machine time <ms> (for programs that never go idle);
 *   it is never sent itself;
 * - ";@resume" is a barrier: the lines after it are withheld until the firmware flushes its input (queue flush
 *   or job kill: xio_flush_to_command / xio_flush_device), like a host that waits for the flush before sending
 *   more. A flush drops any unread lines before the barrier.
 *
 * Output lines from the firmware go to the recorder ("tx").
 */
#include "switches.h"
#include "g2core.h"
#include "canonical_machine.h"
#include "xio.h"

#include <cstdlib>
#include <cerrno>
#include <cctype>
#include <cstring>
#include <string>
#include <vector>

void xio_record_tx(const char *text);

namespace {
struct Timed {
    uint32_t ms;
    std::string text;
};
std::vector<std::string> lines;  // program lines, in order
size_t next_line = 0;
std::vector<Timed> timed;        // injected events, in time order
size_t next_timed = 0;
char line_buffer[512];

bool is_control(const std::string &l) {
    if (l.empty()) { return false; }
    const char c = l[0];
    if (c == '{') { return true; }
    const bool single = (l.size() == 1);
    if (single && (c == '!' || c == '~' || c == ENQ || c == CHAR_RESET || c == CHAR_ALARM)) { return true; }
    if (single && c == '%' && cm_has_hold()) { return true; }
    return false;
}

char *deliver(const std::string &text, devflags_t &flags, uint16_t &size) {
    strncpy(line_buffer, text.c_str(), sizeof(line_buffer) - 1);
    line_buffer[sizeof(line_buffer) - 1] = 0;
    size = (uint16_t)strlen(line_buffer);
    flags = DEV_IS_CTRL | DEV_IS_DATA | DEV_IS_PRIMARY;
    return line_buffer;
}
}  // namespace

/// Load a corpus program (called by the driver before start-up).
bool xio_host_load(const char *path) {
    FILE *f = fopen(path, "r");
    if (!f) { return false; }
    char buf[514];  // 511 payload bytes, optional CRLF, and the terminator
    unsigned line_number = 0;
    auto fail = [&](const char *message) {
        fprintf(stderr, "%s:%u: %s\n", path, line_number, message);
        fclose(f);
        return false;
    };
    auto time_value = [](const char *text, uint32_t &value, const char *&end) {
        if (!std::isdigit(static_cast<unsigned char>(*text))) { return false; }
        char *tail = nullptr;
        errno = 0;
        const unsigned long parsed = strtoul(text, &tail, 10);
        if (errno == ERANGE || parsed > UINT32_MAX) { return false; }
        value = static_cast<uint32_t>(parsed);
        end = tail;
        return true;
    };
    while (fgets(buf, sizeof(buf), f)) {
        ++line_number;
        std::string l(buf);
        if (l.empty()) { return fail("NUL byte in input"); }
        if (l.back() != '\n' && !feof(f)) { return fail("line too long (maximum 511 bytes)"); }
        while (!l.empty() && (l.back() == '\n' || l.back() == '\r')) { l.pop_back(); }
        if (l.size() > 511) { return fail("line too long (maximum 511 bytes)"); }
        if (l == ";@resume") {
            lines.push_back(l);
        } else if (l.rfind(";@end ", 0) == 0) {
            extern uint32_t sim_end_ms;  // main.cpp
            uint32_t ms;
            const char *end;
            if (!time_value(l.c_str() + 6, ms, end)) { return fail("invalid end time"); }
            while (*end == ' ' || *end == '\t') { ++end; }
            if (*end) { return fail("unexpected text after end time"); }
            sim_end_ms = ms;
        } else if (l.rfind(";@switch ", 0) == 0) {
            if (!switches_add(l.c_str() + 9)) { return fail("invalid switch rule"); }
        } else if (l.rfind(";@", 0) == 0) {
            uint32_t ms;
            const char *end;
            if (!time_value(l.c_str() + 2, ms, end)) {
                return fail("unknown directive or invalid event time");
            }
            if (*end != ' ' && *end != '\t') { return fail("event time must be followed by text"); }
            while (*end == ' ' || *end == '\t') { ++end; }
            if (!*end) { return fail("missing timed event text"); }
            if (!timed.empty() && ms < timed.back().ms) { return fail("event times out of order"); }
            timed.push_back({ms, end});
        } else if (!l.empty()) {
            lines.push_back(l);
        }
    }
    if (ferror(f)) { return fail("input read failed"); }
    fclose(f);
    return true;
}

/// True when the host has nothing more to send: every event delivered, and every line delivered or held behind
/// a ";@resume" barrier that no flush will now release.
bool xio_host_drained() {
    const bool lines_done = next_line >= lines.size() || lines[next_line].rfind(";@resume", 0) == 0;
    return lines_done && next_timed >= timed.size();
}

void xio_init(void) {}
stat_t xio_test_assertions(void) { return STAT_OK; }
bool xio_connected() { return true; }
void xio_exit_fake_bootloader() {}

char *xio_readline(devflags_t &flags, uint16_t &size) {
    const uint32_t now = Motate::SysTickTimer.getValue();
    if (next_timed < timed.size() && timed[next_timed].ms <= now) {
        const std::string &t = timed[next_timed].text;
        if ((flags & DEV_IS_DATA) || is_control(t)) {
            next_timed++;
            return deliver(t, flags, size);
        }
    }
    if (next_line < lines.size() && lines[next_line].rfind(";@resume", 0) == 0) {
        return nullptr;  // withheld until a flush
    }
    if (next_line < lines.size()) {
        const std::string &l = lines[next_line];
        if ((flags & DEV_IS_DATA) || is_control(l)) {
            next_line++;
            return deliver(l, flags, size);
        }
    }
    return nullptr;
}

/// Drop unread lines up to the next barrier, and release the lines after it. One '%' flushes twice in the same
/// millisecond (the controller's xio_flush_to_command, then the queue-flush operation's xio_flush_device);
/// both are one flush event, so the second must not drop the lines the first just released.
static void flush_to_resume() {
    static uint32_t last_flush_ms = UINT32_MAX;
    const uint32_t now = Motate::SysTickTimer.getValue();
    if (now == last_flush_ms) { return; }
    last_flush_ms = now;
    while (next_line < lines.size() && lines[next_line].rfind(";@resume", 0) != 0) { next_line++; }
    if (next_line < lines.size()) { next_line++; }  // past the barrier
}

void xio_flush_to_command() { flush_to_resume(); }
void xio_flush_device(devflags_t &) { flush_to_resume(); }

int16_t xio_writeline(const char *buffer, bool only_to_muted) {
    if (!only_to_muted) { xio_record_tx(buffer); }
    return (int16_t)strlen(buffer);
}

size_t xio_write(const char *buffer, size_t size, bool only_to_muted) {
    if (!only_to_muted) {
        std::string s(buffer, size);
        xio_record_tx(s.c_str());
    }
    return size;
}
