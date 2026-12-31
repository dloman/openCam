// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
#include "engine/sim/setup/v3_dialect.h"

#include <string>
#include <utility>

#include "engine/sim/interp/haas_profile.h"

namespace cam::sim::setup {
namespace {

namespace ctl = ::cam::sim::controller;
using V = ctl::SettingValue;

V text(const char* s) { return V::of(std::string(s)); }
V unset() { return V::unset(); }
V number(double v) { return V::of(v); }

V onOff(OnOffSetting s) { return s == OnOffSetting::kUnset ? unset() : text(s == OnOffSetting::kOn ? "on" : "off"); }
V yesNo(YesNoSetting s) { return s == YesNoSetting::kUnset ? unset() : V::of(s == YesNoSetting::kYes); }

}  // namespace

ctl::SettingValues v3Settings(const MachineFile& machine) {
  const ControllerProfile& p = machine.profile;
  ctl::SettingValues v;
  v["control"] = V::of(p.control);
  v["power_up_units"] = text(p.powerUpUnits == Units::kInch ? "inch" : "mm");
  switch (p.dOffsetMeasure) {
    case DOffsetMeasure::kUnset: v["d_offset_measure"] = unset(); break;
    case DOffsetMeasure::kRadius: v["d_offset_measure"] = text("radius"); break;
    case DOffsetMeasure::kDiameter: v["d_offset_measure"] = text("diameter"); break;
  }
  switch (p.compStartup) {
    case CompStartup::kUnset: v["comp_startup"] = unset(); break;
    case CompStartup::kTypeA: v["comp_startup"] = text("type_a"); break;
    case CompStartup::kTypeB: v["comp_startup"] = text("type_b"); break;
  }
  switch (p.compStyle) {
    case CompStyle::kUnset: v["comp_style"] = unset(); break;
    case CompStyle::kFanuc: v["comp_style"] = text("fanuc"); break;
    case CompStyle::kYasnac: v["comp_style"] = text("yasnac"); break;
  }
  v["g73_retract"] = number(p.g73Retract);
  v["g83_clearance"] = number(p.g83Clearance);
  v["g83_retract_above_r"] = number(p.g83RetractAboveR);
  v["arc_radius_tolerance"] = number(p.arcRadiusTolerance);
  v["block_delete"] = p.blockDeleteEither ? text("either") : V::of(p.blockDelete);
  v["max_subprogram_nesting"] = number(p.maxSubprogramNesting);
  v["comp_max_non_plane_blocks"] = number(p.compMaxNonPlaneBlocks);
  switch (p.dwellPWithoutDecimal) {
    case DwellPWithoutDecimal::kUnset: v["dwell_p_without_decimal"] = unset(); break;
    case DwellPWithoutDecimal::kMilliseconds: v["dwell_p_without_decimal"] = text("milliseconds"); break;
    case DwellPWithoutDecimal::kSeconds: v["dwell_p_without_decimal"] = text("seconds"); break;
  }
  v["skip_same_tool_change"] = onOff(p.skipSameToolChange);
  switch (p.g76G77Shift) {
    case BoringShift::kUnset: v["g76_g77_shift"] = unset(); break;
    case BoringShift::kXPlus: v["g76_g77_shift"] = text("x_plus"); break;
    case BoringShift::kXMinus: v["g76_g77_shift"] = text("x_minus"); break;
    case BoringShift::kYPlus: v["g76_g77_shift"] = text("y_plus"); break;
    case BoringShift::kYMinus: v["g76_g77_shift"] = text("y_minus"); break;
  }
  switch (p.coordinateSystem) {
    case CoordinateSystemStyle::kUnset: v["coordinate_system"] = unset(); break;
    case CoordinateSystemStyle::kHaas: v["coordinate_system"] = text("persistent_through_reset"); break;
    case CoordinateSystemStyle::kFanuc: v["coordinate_system"] = text("fanuc"); break;
    case CoordinateSystemStyle::kYasnac: v["coordinate_system"] = text("yasnac"); break;
  }
  v["g154_selects_work_offset"] = yesNo(p.g154SelectsWorkOffset);
  v["optional_stop"] = onOff(p.optionalStop);
  v["g28_cancels_length_offset"] = yesNo(p.g28CancelsLengthOffset);
  switch (p.toolChangeXY) {
    case ToolChangeXYSetting::kUnset: v["tool_change_xy"] = unset(); break;
    case ToolChangeXYSetting::kStay: v["tool_change_xy"] = text("stay"); break;
    case ToolChangeXYSetting::kToolChangePosition: v["tool_change_xy"] = text("tool_change_position"); break;
  }
  v["circular_pocket_path"] =
      p.circularPocketPath == CircularPocketPath::kUnset ? unset() : text("semicircle_lead_in");
  v["g53_ignores_length_offset"] = yesNo(p.g53IgnoresLengthOffset);
  switch (p.g72FirstHole) {
    case BoltLineFirstHole::kUnset: v["g72_first_hole"] = unset(); break;
    case BoltLineFirstHole::kAtStartPoint: v["g72_first_hole"] = text("at_start_point"); break;
    case BoltLineFirstHole::kOneSpacingFromStart: v["g72_first_hole"] = text("one_spacing_from_start"); break;
  }
  v["h_must_match_t"] = V::of(machine.shopRules.hMustMatchT);
  return v;
}

Result<ctl::SettingValues> v3SettingValues(const MachineFile& machine) {
  if (machine.profile.blockDeleteEither)
    return makeError(ErrorCode::kInvalidArgument,
                     "controller_profile.block_delete: \"either\" is two runs, not one setting (choose the position "
                     "of each run with withBlockDelete)");
  return v3Settings(machine);
}

Result<std::shared_ptr<const ctl::Dialect>> v3Dialect(const MachineFile& machine) {
  auto values = v3SettingValues(machine);
  if (!values.ok()) return values.error();
  const auto& profile = haasClassicProfile();
  if (!profile.ok()) return profile.error();
  auto d = ctl::compile(profile.value(), values.value(), "controller_profile");
  if (!d.ok()) return d.error();
  return std::make_shared<const ctl::Dialect>(std::move(d).value());
}

Result<std::shared_ptr<const ctl::Dialect>> machineDialect(const MachineFile& machine) {
  if (machine.version == 3) {
    const auto& profile = haasClassicProfile();
    if (!profile.ok()) return profile.error();
    auto d = ctl::compile(profile.value(), v3Settings(machine), "controller_profile");
    if (!d.ok()) return d.error();
    return std::make_shared<const ctl::Dialect>(std::move(d).value());
  }
  const std::string head = "controller profile '" + machine.controllerProfileRef.path + "' did not load: ";
  if (!machine.loadedProfile)
    return makeError(ErrorCode::kNotFound,
                     head + (machine.profileLoadError.empty() ? std::string("the profile file was not loaded")
                                                              : machine.profileLoadError));
  auto d = ctl::compile(*machine.loadedProfile, machine.controllerSettings, "controller_settings");
  if (!d.ok()) return makeError(d.error().code, head + d.error().message);
  return std::make_shared<const ctl::Dialect>(std::move(d).value());
}

const controller::Resolved* codeParam(const controller::Dialect& dialect, std::string_view behaviour,
                                      std::string_view name) {
  for (const auto* table : {&dialect.gCodes, &dialect.mCodes})
    for (const auto& [x10, c] : *table)
      if (c.behaviour == behaviour) {
        auto it = c.params.find(std::string(name));
        return it == c.params.end() ? nullptr : &it->second;
      }
  return nullptr;
}

std::string codeParamText(const controller::Dialect& dialect, std::string_view behaviour, std::string_view name) {
  const controller::Resolved* r = codeParam(dialect, behaviour, name);
  return r && r->value.kind == controller::ParamValue::Kind::kText ? r->value.text : std::string();
}

}  // namespace cam::sim::setup
