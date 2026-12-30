// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
//
// Test data for the controller profile tests: the shipped profiles and the setting values of the
// shop's Haas (fixtures/hsim/machines/shop_haas_vmc.machine.json controller_profile, with
// coordinate_system "haas" written as the behaviour it stands for, and shop_rules.h_must_match_t).
#pragma once

#include <string>

#include "engine/sim/controller/controller_profile.h"
#include "engine/sim/controller/dialect.h"
#include "engine/testing/data_file.h"

namespace cam::sim::controller::testdata {

inline std::string haasText() { return ::cam::testing::readDataFile("controllers/haas_classic.controller.json"); }
inline std::string k1Text() { return ::cam::testing::readDataFile("controllers/infimaker_k1.controller.json"); }

inline SettingValues shopHaasSettings() {
  using V = SettingValue;
  return {
      {"control", V::of(std::string("Haas classic control (CRT, settings 1-118), software 9.24F"))},
      {"power_up_units", V::of(std::string("inch"))},
      {"d_offset_measure", V::of(std::string("diameter"))},
      {"comp_startup", V::of(std::string("type_a"))},
      {"comp_style", V::of(std::string("fanuc"))},
      {"g73_retract", V::of(0.254)},
      {"g83_clearance", V::of(0.254)},
      {"g83_retract_above_r", V::of(0.12954)},
      {"arc_radius_tolerance", V::of(0.002)},
      {"block_delete", V::of(std::string("either"))},
      {"max_subprogram_nesting", V::of(4.0)},
      {"comp_max_non_plane_blocks", V::of(1.0)},
      {"dwell_p_without_decimal", V::unset()},
      {"skip_same_tool_change", V::of(std::string("on"))},
      {"g76_g77_shift", V::of(std::string("x_minus"))},
      {"coordinate_system", V::of(std::string("persistent_through_reset"))},
      {"g154_selects_work_offset", V::unset()},
      {"optional_stop", V::unset()},
      {"g28_cancels_length_offset", V::unset()},
      {"tool_change_xy", V::of(std::string("stay"))},
      {"circular_pocket_path", V::unset()},
      {"g53_ignores_length_offset", V::unset()},
      {"g72_first_hole", V::unset()},
      {"h_must_match_t", V::of(true)},
  };
}

}  // namespace cam::sim::controller::testdata
