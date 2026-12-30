// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
//
// RFC 0011 card C4: what an hsim.machine/3 file means as a controller dialect. A /3 file names no
// controller profile; its controller_profile values are the settings of the Haas classic profile
// (controllers/haas_classic.controller.json, RFC 0011 section 1). v3SettingValues maps them onto
// the profile's setting names, and v3Dialect compiles the profile with them: the dialect
// buildSimulationInputs puts in InterpOptions::dialect. Card C5 adds /4 files, which name their
// profile.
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
// ("controller_profile.g73_retract: ...") when a value is outside what the profile accepts, or when
// block_delete is "either".
#pragma once

#include <memory>

#include "engine/sim/controller/dialect.h"
#include "engine/sim/setup/hsim_setup.h"
#include "engine/types/result.h"

namespace cam::sim::setup {

Result<controller::SettingValues> v3SettingValues(const MachineFile& machine);

Result<std::shared_ptr<const controller::Dialect>> v3Dialect(const MachineFile& machine);

}  // namespace cam::sim::setup
