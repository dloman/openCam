// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
#include "engine/sim/interp/test_dialect.h"

#include <string>
#include <utility>

#include "engine/sim/interp/haas_profile.h"
#include "engine/testing/cam_test.h"

namespace cam::sim::testdialect {

namespace ctl = ::cam::sim::controller;

ctl::SettingValue setting(const char* text) { return ctl::SettingValue::of(std::string(text)); }
ctl::SettingValue setting(double number) { return ctl::SettingValue::of(number); }
ctl::SettingValue setting(int number) { return ctl::SettingValue::of(static_cast<double>(number)); }
ctl::SettingValue setting(bool value) { return ctl::SettingValue::of(value); }
ctl::SettingValue unsetSetting() { return ctl::SettingValue::unset(); }

ctl::SettingValues haasTestSettings() {
  return {
      {"control", setting("interpreter tests")},
      {"power_up_units", setting("mm")},
      {"d_offset_measure", unsetSetting()},
      {"comp_startup", unsetSetting()},
      {"comp_style", unsetSetting()},
      {"g73_retract", setting(0.5)},
      {"g83_clearance", setting(1.0)},
      {"g83_retract_above_r", setting(0.0)},
      {"arc_radius_tolerance", setting(0.002)},
      {"block_delete", setting(true)},
      {"max_subprogram_nesting", setting(4)},
      {"comp_max_non_plane_blocks", setting(1)},
      {"dwell_p_without_decimal", unsetSetting()},
      {"skip_same_tool_change", unsetSetting()},
      {"g76_g77_shift", unsetSetting()},
      {"coordinate_system", unsetSetting()},
      {"g154_selects_work_offset", unsetSetting()},
      {"optional_stop", unsetSetting()},
      {"g28_cancels_length_offset", unsetSetting()},
      {"tool_change_xy", unsetSetting()},
      {"circular_pocket_path", unsetSetting()},
      {"g53_ignores_length_offset", unsetSetting()},
      {"g72_first_hole", unsetSetting()},
      {"h_must_match_t", setting(false)},
  };
}

std::shared_ptr<const ctl::Dialect> haasTestDialect(const ctl::SettingValues& changes) {
  const auto& profile = haasClassicProfile();
  if (!profile.ok()) {
    ::cam::testing::reportFailure(__FILE__, __LINE__, profile.error().message);
    return nullptr;
  }
  ctl::SettingValues values = haasTestSettings();
  for (const auto& [name, value] : changes) values[name] = value;
  auto d = ctl::compile(profile.value(), values);
  if (!d.ok()) {
    ::cam::testing::reportFailure(__FILE__, __LINE__, "test dialect: " + d.error().message);
    return nullptr;
  }
  return std::make_shared<const ctl::Dialect>(std::move(d).value());
}

InterpOptions haasTestOptions(const ctl::SettingValues& changes) {
  InterpOptions o;
  o.dialect = haasTestDialect(changes);
  return o;
}

void changeSettings(InterpOptions& options, const ctl::SettingValues& changes) {
  ctl::SettingValues values;
  if (options.dialect)
    for (const auto& [name, s] : options.dialect->settings) values[name] = s.value;
  for (const auto& [name, value] : changes) values[name] = value;
  options.dialect = haasTestDialect(values);
}

}  // namespace cam::sim::testdialect
