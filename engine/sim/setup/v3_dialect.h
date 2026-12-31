// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
//
// RFC 0011 card C4: what an hsim.machine/3 file means as a controller dialect. A /3 file names no
// controller profile; its controller_profile values are the settings of the Haas classic profile
// (controllers/haas_classic.controller.json, RFC 0011 section 1). v3SettingValues maps them onto
// the profile's setting names, and v3Dialect compiles the profile with them: the dialect
// buildSimulationInputs puts in InterpOptions::dialect. Version 4 files name their profile
// (card C5): machineDialect compiles whichever the file means.
//
// Mapping (/3 key -> profile setting): control, power_up_units, d_offset_measure, comp_startup,
// comp_style, g73_retract, g83_clearance, g83_retract_above_r, arc_radius_tolerance, block_delete
// (the position of this run; "either" has no single value: refused until withBlockDelete picks one),
// max_subprogram_nesting, comp_max_non_plane_blocks, dwell_p_without_decimal,
// skip_same_tool_change, g76_g77_shift, coordinate_system ("haas" -> persistent_through_reset),
// g154_selects_work_offset, optional_stop, g28_cancels_length_offset, tool_change_xy,
// circular_pocket_path, g53_ignores_length_offset, g72_first_hole, and shop_rules.h_must_match_t ->
// h_must_match_t (Setting 15). Every "unset" stays "unset".
//
// Contract: pure and deterministic. Errors (kInvalidArgument) name the setting
// ("controller_profile.g73_retract: ...") when a value is outside what the profile accepts, or (for
// v3SettingValues and v3Dialect, which make one run's dialect) when block_delete is "either".
#pragma once

#include <memory>
#include <string>
#include <string_view>

#include "engine/sim/controller/dialect.h"
#include "engine/sim/setup/hsim_setup.h"
#include "engine/types/result.h"

namespace cam::sim::setup {

// The mapping above, block_delete "either" kept as the text "either" (a value the profile's switch
// setting accepts): the controller_settings of the file's version 4 form (toVersion4).
controller::SettingValues v3Settings(const MachineFile& machine);

// v3Settings, refusing "either" (one run needs one switch position).
Result<controller::SettingValues> v3SettingValues(const MachineFile& machine);

Result<std::shared_ptr<const controller::Dialect>> v3Dialect(const MachineFile& machine);

// The dialect a machine file means, block_delete "either" allowed (the pre-run check uses it for
// the registers and the post's cycles; buildSimulationInputs refuses "either" first).
//   Version 3: the Haas classic profile compiled with v3Settings.
//   Version 4: the profile the caller attached (attachControllerProfile) compiled with
//     controller_settings. Errors read "controller profile '<path>' did not load: <reason>": the
//     profile was not attached, did not read, had another id, or does not accept the settings
//     (a missing, extra or ill-typed setting, named "controller_settings.<name>: ...").
Result<std::shared_ptr<const controller::Dialect>> machineDialect(const MachineFile& machine);

// RFC 0011 card C6: the resolved parameter `name` of the dialect's first code (G codes, then M
// codes) with `behaviour`, e.g. ("tool.change", "skip_same_tool") or ("dwell",
// "p_without_decimal"): the setting value it names, with that setting's name in Resolved::setting.
// nullptr when the dialect has no such code or the code no such parameter. For the parts of hsim
// besides the interpreter (machine model, cycle time) that act on what a code's setting says.
const controller::Resolved* codeParam(const controller::Dialect& dialect, std::string_view behaviour,
                                      std::string_view name);
// codeParam's text value; "" when there is none, it is unset, or it is not text.
std::string codeParamText(const controller::Dialect& dialect, std::string_view behaviour,
                          std::string_view name);

}  // namespace cam::sim::setup
