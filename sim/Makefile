# SPDX-License-Identifier: GPL-2.0-only
# Copyright (c) 2026 Riley Porter
# g2core-sim: host build of the motion code. See docs/simulator.md.
BUILD ?= build
TRACES ?= 0
COVERAGE ?= 0
OPT ?= -O2
SANITIZE ?=
# Upstream motion sources compile unmodified; host/include shadows the hardware headers they reach.
G2       := ../g2core
CXX      ?= g++
CC       ?= cc
export CXX CC CPPFLAGS CXXFLAGS LDFLAGS
CXXFLAGS := -std=gnu++17 -fno-rtti -fno-exceptions -m32 -msse2 -mfpmath=sse -ffp-contract=off -fno-fast-math $(OPT) -g \
            -Wall -Wno-unknown-pragmas -MMD -MP   # -MMD -MP: rebuild when any included header changes
CPPFLAGS := -Ihost/include -I$(G2) -I$(G2)/device/esc_spindle -DSETTINGS_FILE=settings_default.h -DG2_HOST_SIM=1
MOTION   := canonical_machine gcode_parser planner plan_line plan_zoid plan_exec plan_arc kinematics \
            cycle_feedhold util stepper config config_app alarm encoder report text_parser json_parser \
            spindle coolant cycle_homing cycle_probing cycle_jogging safety_manager gpio controller help persistence
OBJS     := $(MOTION:%=$(BUILD)/%.o)
HOST     := board_stubs board_gpio board_hardware temperature_stub globals recorder meta_record meta_motion xio_host upstream_fixes main format spin_waits libm_musl switches config_dump
# The executor -> stepper calls are recorded by redirecting them (host/src/recorder.cpp).
WRAP     := cbrtf hypotf atan2f sincosf sinf cosf _Z20st_request_load_movev _Z15mp_json_commandPc _Z18mp_planner_is_fullPK9mpPlanner _Z12st_prep_lineffPKfS0_f _Z12st_prep_linePKfS0_S0_S0_f _Z13st_prep_dwellf _Z15st_prep_commandPv \
            _Z25st_prep_out_of_band_dwellf _Z16mp_queue_commandPFvPfPbES_S0_
ifeq ($(TRACES),1)
CPPFLAGS += -DG2_SIM_TRACES=1
HOST += trace_line trace_parser trace_cm trace_planner trace_wraps trace_cycles
-include host/trace_wraps.mk
WRAP += $(TRACE_WRAP) _Z18is_a_toolhead_busyv
endif
LDFLAGS  := -m32 $(WRAP:%=-Wl,--wrap=%)
ifneq ($(strip $(SANITIZE) $(filter -O0,$(OPT)) $(filter 1,$(COVERAGE))),)
HOST += sanitizer_bases
endif
HOST_OBJS:= $(HOST:%=$(BUILD)/host_%.o)

all: $(BUILD)/g2core-sim

# Separate object directories keep optional build flags out of the normal gate.
coverage:
	$(MAKE) BUILD=build-coverage COVERAGE=1 all

unoptimized:
	$(MAKE) BUILD=build-unoptimized OPT=-O0 all

print-motion-objects:
	@echo $(OBJS)

print-wrappers:
	@echo $(WRAP)

traces:
	$(MAKE) BUILD=build-traces TRACES=1 all

$(BUILD)/g2core-sim: $(OBJS) $(HOST_OBJS)
	$(CXX) $(LDFLAGS) $^ -o $@ -lm

$(BUILD):
	mkdir -p $(BUILD)

$(OBJS) $(HOST_OBJS): $(BUILD)/compiler.json

# Recheck compiler identity and flags each invocation, touching only on change.
$(BUILD)/compiler.json: FORCE | $(BUILD)
	python3 scripts/compiler.py $@

FORCE:

$(BUILD)/host_%.o: host/src/%.cpp Makefile | $(BUILD)
	$(CXX) $(CPPFLAGS) $(CXXFLAGS) -c $< -o $@
$(BUILD)/%.o: $(G2)/%.cpp Makefile | $(BUILD)
	$(CXX) $(CPPFLAGS) $(CXXFLAGS) -c $< -o $@
# upstream_fixes.cpp queues planner.cpp's static _exec_json_command; make the symbol linkable (no code change)
$(BUILD)/planner.o: $(G2)/planner.cpp Makefile | $(BUILD)
	$(CXX) $(CPPFLAGS) $(CXXFLAGS) -c $< -o $@
	objcopy --globalize-symbol=_ZL18_exec_json_commandPfPb $@
# Read-only lifecycle observer: expose the private runtime counter, without changing its code.
$(BUILD)/stepper.o: $(G2)/stepper.cpp Makefile | $(BUILD)
	$(CXX) $(CPPFLAGS) $(CXXFLAGS) -c $< -o $@
	objcopy --globalize-symbol=_ZL6st_run $@
ifneq ($(strip $(SANITIZE)),)
# vptr needs RTTI; firmware and this simulator are built with -fno-rtti.
CXXFLAGS += -O1 -fsanitize=$(SANITIZE) -fno-sanitize=vptr -fsanitize-recover=address,undefined -fno-omit-frame-pointer
LDFLAGS += -fsanitize=$(SANITIZE)
endif

ifeq ($(COVERAGE),1)
CXXFLAGS += -O0 --coverage
LDFLAGS += --coverage
endif

-include $(OBJS:.o=.d) $(HOST_OBJS:.o=.d)

clean:
	rm -rf $(BUILD)/*
.PHONY: FORCE all clean traces unoptimized print-motion-objects print-wrappers coverage
