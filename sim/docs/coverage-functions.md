<!-- SPDX-License-Identifier: GPL-2.0-only -->
<!-- Copyright (c) 2026 Riley Porter -->

# Largest uncovered function regions

Up to three functions with the most missed executable lines per compiled `.cpp` file. A partially covered function can be called many times while its failure branch is never taken. “Missed/total” is unique executable lines inside that function. Header templates and their missed lines are available in the HTML report.

| File | Function (source line) | Missed/total; calls | Purpose |
|---|---|---:|---|
| `alarm.cpp` | [`cm_parse_clear`](../../g2core/alarm.cpp#L97) (97) | 2/6; 3586 | Parse program stop/end while an alarm is clearable. |
| `alarm.cpp` | [`cm_alarm`](../../g2core/alarm.cpp#L166) (166) | 1/8; 5 | Enter and report alarm state. |
| `alarm.cpp` | [`cm_shutdown`](../../g2core/alarm.cpp#L195) (195) | 1/13; 2 | Enter and report shutdown state. |
| `canonical_machine.cpp` | [`cm_dam`](../../g2core/canonical_machine.cpp#L2735) (2735) | 20/20; 0 | Diagnostic dump of canonical-machine state. |
| `canonical_machine.cpp` | [`cm_test_soft_limits`](../../g2core/canonical_machine.cpp#L882) (882) | 13/16; 2468 | Check homed-axis targets against configured travel limits. |
| `canonical_machine.cpp` | [`cm_get_combined_state`](../../g2core/canonical_machine.cpp#L375) (375) | 6/24; 2532 | Combine machine/cycle/motion state for status. |
| `config.cpp` | [`nv_add_integer`](../../g2core/config.cpp#L630) (630) | 12/12; 0 | Append an integer to a response object. |
| `config.cpp` | [`nv_add_data`](../../g2core/config.cpp#L648) (648) | 12/12; 0 | Append raw data to a response object. |
| `config.cpp` | [`nv_add_float`](../../g2core/config.cpp#L666) (666) | 12/12; 0 | Append a floating-point response value. |
| `config_app.cpp` | [`_set_int_tests`](../../g2core/config_app.cpp#L2060) (2060) | 8/12; 3275 | Validate integer configuration values against type and range. |
| `config_app.cpp` | [`set_float_range`](../../g2core/config_app.cpp#L2031) (2031) | 4/16; 4029 | Validate and assign a floating-point setting. |
| `config_app.cpp` | [`get_boolean`](../../g2core/config_app.cpp#L2079) (2079) | 4/4; 0 | Read a boolean setting into a response object. |
| `controller.cpp` | [`_dispatch_kernel`](../../g2core/controller.cpp#L242) (242) | 10/42; 3950 | Select and dispatch controller input/protocol commands. |
| `controller.cpp` | [`controller_set_connected`](../../g2core/controller.cpp#L397) (397) | 8/8; 0 | Change transport connection state. |
| `controller.cpp` | [`controller_set_muted`](../../g2core/controller.cpp#L415) (415) | 7/7; 0 | Change transport mute state. |
| `coolant.cpp` | [`_exec_coolant_helper`](../../g2core/coolant.cpp#L114) (114) | 4/26; 291 | Apply a channel coolant command. |
| `coolant.cpp` | [`coolant_control_sync`](../../g2core/coolant.cpp#L100) (100) | 1/7; 38 | Queue synchronized coolant changes. |
| `coolant.cpp` | [`_exec_coolant_control`](../../g2core/coolant.cpp#L152) (152) | 1/8; 153 | Execute a queued coolant change. |
| `cycle_feedhold.cpp` | [`cm_request_feedhold`](../../g2core/cycle_feedhold.cpp#L595) (595) | 24/54; 27 | Choose hold type and exit actions. |
| `cycle_feedhold.cpp` | [`cmOperation::repack`](../../g2core/cycle_feedhold.cpp#L128) (128) | 15/15; 0 | Compact the pending action queue when space is exhausted. |
| `cycle_feedhold.cpp` | [`_start_cycle_restart`](../../g2core/cycle_feedhold.cpp#L408) (408) | 14/28; 15107 | Schedule restart according to hold state and queued actions. |
| `cycle_homing.cpp` | [`_get_next_axis`](../../g2core/cycle_homing.cpp#L498) (498) | 38/56; 4 | Select homing axes and configure per-motor homing. |
| `cycle_homing.cpp` | [`_homing_axis_start`](../../g2core/cycle_homing.cpp#L267) (267) | 10/35; 4 | Start one axis homing sequence. |
| `cycle_homing.cpp` | [`_homing_axis_clear_init`](../../g2core/cycle_homing.cpp#L343) (343) | 5/8; 1 | Handle a switch active at homing start. |
| `cycle_jogging.cpp` | [`cm_jogging_cycle_callback`](../../g2core/cycle_jogging.cpp#L126) (126) | 1/8; 45399071 | Advance the jogging state machine. |
| `cycle_probing.cpp` | [`cm_set_probe`](../../g2core/cycle_probing.cpp#L84) (84) | 8/8; 0 | Store the current position as a probe result. |
| `cycle_probing.cpp` | [`cm_straight_probe`](../../g2core/cycle_probing.cpp#L200) (200) | 4/23; 8 | Validate and initialize a probe move. |
| `cycle_probing.cpp` | [`cm_abort_probing`](../../g2core/cycle_probing.cpp#L279) (279) | 3/10; 10 | Abort and finalize a probe cycle. |
| `encoder.cpp` | [`encoder_reset`](../../g2core/encoder.cpp#L51) (51) | 1/1; 0 | Clear encoder state. |
| `encoder.cpp` | [`encoder_test_assertions`](../../g2core/encoder.cpp#L62) (62) | 1/4; 72438410 | Check encoder integrity sentinels. |
| `encoder.cpp` | [`en_set_encoder_steps`](../../g2core/encoder.cpp#L77) (77) | 1/1; 0 | Set an encoder position. |
| `gcode_parser.cpp` | [`_parse_gcode_block`](../../g2core/gcode_parser.cpp#L655) (655) | 10/149; 2830 | Decode G/M codes and words. |
| `gcode_parser.cpp` | [`_normalize_gcode_block`](../../g2core/gcode_parser.cpp#L367) (367) | 5/108; 3176 | Normalize comments, case and checksum syntax. |
| `gcode_parser.cpp` | [`_execute_gcode_block`](../../g2core/gcode_parser.cpp#L933) (933) | 4/80; 2801 | Dispatch parsed canonical actions. |
| `gpio.cpp` | [`gpio_set_input_lockout`](../../g2core/gpio.cpp#L106) (106) | 4/4; 0 | Set input debounce/lockout duration. |
| `gpio.cpp` | [`din_print_state`](../../g2core/gpio.cpp#L415) (415) | 4/4; 0 | Print a digital input state. |
| `gpio.cpp` | [`dout_print_out_state`](../../g2core/gpio.cpp#L423) (423) | 4/4; 0 | Print a digital output state. |
| `help.cpp` | [`help_stub`](../../g2core/help.cpp#L28) (28) | 1/1; 0 | Fallback help entry. |
| `json_parser.cpp` | [`_get_nv_pair`](../../g2core/json_parser.cpp#L250) (250) | 7/75; 745 | Parse a JSON token/value pair. |
| `json_parser.cpp` | [`json_print_response`](../../g2core/json_parser.cpp#L548) (548) | 6/42; 4020 | Select and serialize response fields. |
| `json_parser.cpp` | [`_json_parser_kernal`](../../g2core/json_parser.cpp#L148) (148) | 4/24; 735 | Build the JSON name/value list. |
| `kinematics.cpp` | [`kn_config_changed`](../../g2core/kinematics.cpp#L394) (394) | 2/11; 1196 | Reconfigure motor/axis kinematics after settings changes. |
| `persistence.cpp` | [`persistence_init`](../../g2core/persistence.cpp#L36) (36) | 1/4; 58 | Initialize a real persistence backend if one is attached. |
| `persistence.cpp` | [`read_persistent_value`](../../g2core/persistence.cpp#L50) (50) | 1/4; 58 | Read settings from an attached persistence backend. |
| `persistence.cpp` | [`write_persistent_value`](../../g2core/persistence.cpp#L66) (66) | 1/4; 22545 | Persist a changed setting through a backend. |
| `plan_arc.cpp` | [`cm_arc_feed`](../../g2core/plan_arc.cpp#L100) (100) | 8/77; 119 | Validate arc geometry and initialize interpolation. |
| `plan_exec.cpp` | [`_exec_aline_feedhold`](../../g2core/plan_exec.cpp#L1006) (1006) | 9/61; 2773 | Replan/decelerate an active segment during feedhold. |
| `plan_exec.cpp` | [`_exec_aline_head`](../../g2core/plan_exec.cpp#L740) (740) | 6/29; 28702 | Generate the acceleration head. |
| `plan_exec.cpp` | [`mp_exec_move`](../../g2core/plan_exec.cpp#L241) (241) | 5/26; 613817 | Dispatch the next queued motion/command block. |
| `plan_line.cpp` | [`_calculate_junction_vmax`](../../g2core/plan_line.cpp#L639) (639) | 8/27; 4555 | Calculate a corner-speed limit from directions and jerk. |
| `plan_line.cpp` | [`mp_plan_block_list`](../../g2core/plan_line.cpp#L255) (255) | 2/12; 64714411 | Plan and propagate lookahead through queued blocks. |
| `plan_line.cpp` | [`mp_zero_segment_velocity`](../../g2core/plan_line.cpp#L77) (77) | 1/1; 0 | Force the runtime segment speed to zero. |
| `plan_zoid.cpp` | [`_get_meet_velocity`](../../g2core/plan_zoid.cpp#L497) (497) | 4/47; 619 | Solve the velocity at which acceleration and braking ramps meet. |
| `plan_zoid.cpp` | [`mp_calculate_ramps`](../../g2core/plan_zoid.cpp#L121) (121) | 2/103; 4467 | Choose and size head/body/tail ramps. |
| `plan_zoid.cpp` | [`mp_get_target_velocity`](../../g2core/plan_zoid.cpp#L396) (396) | 1/18; 91566 | Compute a reachable velocity over a distance. |
| `planner.cpp` | [`mp_set_target_steps`](../../g2core/planner.cpp#L318) (318) | 10/10; 0 | Seed runtime target steps from external positions. |
| `planner.cpp` | [`_exec_json_wait`](../../g2core/planner.cpp#L419) (419) | 7/17; 1 | Wait for a queued JSON condition. |
| `planner.cpp` | [`mp_unget_write_buffer`](../../g2core/planner.cpp#L828) (828) | 6/6; 0 | Return an unused planner write buffer. |
| `report.cpp` | [`job_populate_job_report`](../../g2core/report.cpp#L697) (697) | 15/15; 0 | Populate job-report fields. |
| `report.cpp` | [`qr_queue_report_callback`](../../g2core/report.cpp#L606) (606) | 13/17; 72438409 | Emit configured queue reports. |
| `report.cpp` | [`job_set_job_report`](../../g2core/report.cpp#L724) (724) | 11/11; 0 | Configure job-report fields. |
| `safety_manager.cpp` | No missed executable lines in this translation unit | — | Header branches may still be uncovered. |
| `spindle.cpp` | [`spindle_get_speed`](../../g2core/spindle.cpp#L103) (103) | 3/3; 0 | Read active toolhead spindle speed. |
| `spindle.cpp` | [`is_spindle_ready_to_resume`](../../g2core/spindle.cpp#L127) (127) | 3/3; 0 | Check toolhead readiness before resuming. |
| `spindle.cpp` | [`sp_get_spep`](../../g2core/spindle.cpp#L201) (201) | 2/2; 0 | Read spindle enable-output polarity. |
| `stepper.cpp` | [`st_prep_line`](../../g2core/stepper.cpp#L782) (782) | 35/35; 0 | Prepare scalar or per-motor-velocity DDA coefficients. |
| `stepper.cpp` | [`st_set_su`](../../g2core/stepper.cpp#L1063) (1063) | 13/13; 0 | Set motor steps-per-unit configuration. |
| `stepper.cpp` | [`st_prep_line`](../../g2core/stepper.cpp#L670) (670) | 10/35; 613400 | Prepare scalar or per-motor-velocity DDA coefficients. |
| `text_parser.cpp` | [`tx_print`](../../g2core/text_parser.cpp#L221) (221) | 6/6; 0 | Print a text response entry. |
| `text_parser.cpp` | [`text_print_bool`](../../g2core/text_parser.cpp#L265) (265) | 4/4; 0 | Format a boolean in text mode. |
| `text_parser.cpp` | [`text_response`](../../g2core/text_parser.cpp#L154) (154) | 1/15; 45 | Emit a text-mode response/prompt. |
| `util.cpp` | [`set_vector_by_axis`](../../g2core/util.cpp#L95) (95) | 10/10; 0 | Construct a one-axis vector. |
| `util.cpp` | [`vector_equal`](../../g2core/util.cpp#L61) (61) | 9/9; 0 | Compare vectors within float precision. |
| `util.cpp` | [`set_vector`](../../g2core/util.cpp#L84) (84) | 8/8; 0 | Construct a six-axis vector. |
