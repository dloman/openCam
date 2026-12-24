// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
// Writers for the hsim machine and job files. Deterministic: fixed key order, shortest
// round-trip numbers, collections in their canonical order.
#include <algorithm>
#include <string>
#include <vector>

#include "engine/sim/setup/hsim_setup.h"
#include "engine/sim/setup/json_text.h"
#include "engine/tools/tool_library_file.h"
#include "engine/types/units.h"

namespace cam::sim::setup {
namespace {

using detail::number;
using detail::quoted;
using detail::remapToolField;
using detail::vec;

std::string boolean(bool b) { return b ? "true" : "false"; }

const char* controllerName(ControllerFamily c) {
  switch (c) {
    case ControllerFamily::kFanuc: return "fanuc";
    case ControllerFamily::kHaas: return "haas";
    case ControllerFamily::kLinuxCnc: return "linuxcnc";
    case ControllerFamily::kGrbl: return "grbl";
    case ControllerFamily::kSiemens: return "siemens";
    case ControllerFamily::kHeidenhain: return "heidenhain";
  }
  return "?";
}

std::string shapeText(const Shape& s) {
  switch (s.kind) {
    case ShapeKind::kBox:
      return "\"shape\": \"box\", \"min\": " + vec(s.box.min) + ", \"max\": " + vec(s.box.max);
    case ShapeKind::kCylinder:
      return "\"shape\": \"cylinder\", \"base_center\": " + vec(s.baseCenter) + ", \"axis\": " + vec(s.axis) +
             ", \"radius\": " + number(s.radius) + ", \"length\": " + number(s.length);
    case ShapeKind::kStl:
      return "\"shape\": \"stl\", \"path\": " + quoted(s.stlPath) + ", \"placement\": {\"origin\": " +
             vec(s.placement.origin) + ", \"x\": " + vec(s.placement.x) + ", \"y\": " + vec(s.placement.y) + "}";
  }
  return "";
}

std::string jointText(const Joint& j) {
  std::string o = "{\"type\": " + quoted(jointTypeName(j.type));
  if (j.type == JointType::kLinear) {
    o += ", \"axis\": " + vec(j.axis) + ", \"min\": " + number(j.min) + ", \"max\": " + number(j.max) +
         ", \"max_feed\": " + number(j.maxFeed) + ", \"rapid_rate\": " + number(j.rapidRate);
  } else if (j.type == JointType::kRotary) {
    o += ", \"axis\": " + vec(j.axis) + ", \"origin\": " + vec(j.origin);
    if (j.continuous) {
      o += ", \"continuous\": true";
    } else {
      o += ", \"min_deg\": " + number(radToDeg(j.min)) + ", \"max_deg\": " + number(radToDeg(j.max));
    }
    o += ", \"max_feed_deg_per_min\": " + number(radToDeg(j.maxFeed)) +
         ", \"rapid_rate_deg_per_min\": " + number(radToDeg(j.rapidRate));
  }
  return o + "}";
}

const char* unitsName(Units u) { return u == Units::kMm ? "mm" : "inch"; }
const char* measureName(DOffsetMeasure m) {
  switch (m) {
    case DOffsetMeasure::kUnset: return "unset";
    case DOffsetMeasure::kRadius: return "radius";
    case DOffsetMeasure::kDiameter: return "diameter";
  }
  return "?";
}
const char* styleName(CompStyle c) {
  switch (c) {
    case CompStyle::kUnset: return "unset";
    case CompStyle::kFanuc: return "fanuc";
    case CompStyle::kYasnac: return "yasnac";
  }
  return "?";
}
const char* startupName(CompStartup c) {
  switch (c) {
    case CompStartup::kUnset: return "unset";
    case CompStartup::kTypeA: return "type_a";
    case CompStartup::kTypeB: return "type_b";
  }
  return "?";
}
const char* dwellName(DwellPWithoutDecimal d) {
  switch (d) {
    case DwellPWithoutDecimal::kUnset: return "unset";
    case DwellPWithoutDecimal::kMilliseconds: return "milliseconds";
    case DwellPWithoutDecimal::kSeconds: return "seconds";
  }
  return "?";
}

const char* shiftName(BoringShift v) {
  switch (v) {
    case BoringShift::kUnset: return "unset";
    case BoringShift::kXPlus: return "x_plus";
    case BoringShift::kXMinus: return "x_minus";
    case BoringShift::kYPlus: return "y_plus";
    case BoringShift::kYMinus: return "y_minus";
  }
  return "?";
}

const char* coordinateName(CoordinateSystemStyle v) {
  switch (v) {
    case CoordinateSystemStyle::kUnset: return "unset";
    case CoordinateSystemStyle::kFanuc: return "fanuc";
    case CoordinateSystemStyle::kHaas: return "haas";
    case CoordinateSystemStyle::kYasnac: return "yasnac";
  }
  return "?";
}

std::string yesNoText(YesNoSetting v) {
  return v == YesNoSetting::kUnset ? "\"unset\"" : v == YesNoSetting::kYes ? "true" : "false";
}

const char* onOffName(OnOffSetting v) {
  switch (v) {
    case OnOffSetting::kUnset: return "unset";
    case OnOffSetting::kOff: return "off";
    case OnOffSetting::kOn: return "on";
  }
  return "?";
}

std::string placeholdersText(const std::vector<Placeholder>& placeholders) {
  std::string o = "  \"placeholders\": [";
  for (std::size_t i = 0; i < placeholders.size(); ++i) {
    o += i ? ",\n" : "\n";
    o += "    {\"field\": " + quoted(placeholders[i].field) + ", \"note\": " + quoted(placeholders[i].note) + "}";
  }
  o += placeholders.empty() ? "]\n" : "\n  ]\n";
  return o;
}

std::string registersText(const std::map<int, OffsetRegister>& regs) {
  if (regs.empty()) return "{}";
  std::string o = "{";
  bool first = true;
  for (const auto& [n, r] : regs) {
    o += first ? "\n" : ",\n";
    first = false;
    o += "    " + quoted(std::to_string(n)) + ": {\"geometry\": " + number(r.geometry) + ", \"wear\": " + number(r.wear) + "}";
  }
  return o + "\n  }";
}

// Indents every line after the first by `pad` (for embedding a multi-line JSON text).
std::string indent(const std::string& text, const std::string& pad) {
  std::string o;
  for (std::size_t i = 0; i < text.size(); ++i) {
    o += text[i];
    if (text[i] == '\n' && i + 1 < text.size()) o += pad;
  }
  while (!o.empty() && o.back() == '\n') o.pop_back();
  return o;
}

}  // namespace

std::string writeMachineFile(const MachineFile& f) {
  const MachineDefinition& m = f.machine;
  std::string o = "{\n";
  o += "  \"schema\": " + quoted(kMachineSchema) + ",\n";
  o += "  \"units\": \"mm\",\n";
  o += "  \"id\": " + quoted(f.id) + ",\n";
  o += "  \"name\": " + quoted(m.name) + ",\n";
  o += "  \"description\": " + quoted(f.description) + ",\n";
  o += "  \"controller\": " + quoted(controllerName(m.controller)) + ",\n";
  o += "  \"max_spindle_rpm\": " + number(m.maxSpindleRpm) + ",\n";
  o += "  \"tool_capacity\": " + std::to_string(m.toolCapacity) + ",\n";
  const MachineCapabilities& c = m.capabilities;
  o += "  \"capabilities\": {\"cycles\": [";
  for (std::size_t i = 0; i < c.cycles.size(); ++i) o += (i ? ", " : "") + quoted(c.cycles[i]);
  o += "], \"cutter_compensation\": " + boolean(c.cutterCompensation) +
       ", \"arcs_ijk_incremental\": " + boolean(c.arcsIJKIncremental) +
       ",\n                   \"max_arc_sweep_deg\": " + number(radToDeg(c.maxArcSweepRad)) +
       ", \"tilted_plane\": " + boolean(c.tiltedPlane) + ", \"tool_center_point\": " + boolean(c.toolCenterPoint) +
       ", \"inverse_time_feed\": " + boolean(c.inverseTimeFeed) + "},\n";
  o += "  \"links\": [";
  for (std::size_t i = 0; i < m.links.size(); ++i) {
    const Link& l = m.links[i];
    o += i ? ",\n" : "\n";
    o += "    {\"name\": " + quoted(l.name) + ", \"parent\": " + quoted(l.parent) + ", \"address\": " +
         quoted(l.address) + ",\n     \"joint\": " + jointText(l.joint) + "}";
  }
  o += "\n  ],\n";
  o += "  \"spindle\": {\"link\": " + quoted(m.spindle.link) + ", \"gauge_point\": " + vec(m.spindle.gaugePoint) +
       ", \"tool_direction\": " + vec(m.spindle.toolDirection) + "},\n";
  o += "  \"workpiece_link\": " + quoted(m.workpieceLink) + ",\n";
  o += "  \"kinematic_type\": " + quoted(kinematicTypeName(m.kinematicType)) + ",\n";
  if (m.toolChangePosition) o += "  \"tool_change_position\": " + vec(*m.toolChangePosition) + ",\n";
  if (const auto& tc = f.toolChanger) {
    auto xy = [](Vec2 v) { return "[" + number(v.x) + ", " + number(v.y) + "]"; };
    o += "  \"tool_changer\": {\"type\": " + quoted(toolChangerTypeName(tc->type)) +
         ", \"pockets\": " + std::to_string(tc->pockets) +
         ", \"center_in\": " + xy(tc->centerIn) + ", \"center_parked\": " + xy(tc->centerParked) +
         ", \"diameter\": " + number(tc->diameter) + ", \"underside_z\": " + number(tc->undersideZ) + "},\n";
  }
  o += "  \"bodies\": [";
  for (std::size_t i = 0; i < f.bodies.size(); ++i) {
    const BodySpec& b = f.bodies[i];
    o += i ? ",\n" : "\n";
    o += "    {\"name\": " + quoted(b.name) + ", \"link\": " + quoted(b.link) + ",\n     " + shapeText(b.shape) + "}";
  }
  o += f.bodies.empty() ? "],\n" : "\n  ],\n";
  const ControllerProfile& p = f.profile;
  o += "  \"controller_profile\": {\n";
  o += "    \"control\": " + quoted(p.control) + ",\n";
  o += "    \"power_up_units\": " + quoted(unitsName(p.powerUpUnits)) + ",\n";
  o += "    \"d_offset_measure\": " + quoted(measureName(p.dOffsetMeasure)) + ",\n";
  o += "    \"comp_startup\": " + quoted(startupName(p.compStartup)) + ",\n";
  o += "    \"comp_style\": " + quoted(styleName(p.compStyle)) + ",\n";
  o += "    \"g73_retract\": " + number(p.g73Retract) + ",\n";
  o += "    \"g83_clearance\": " + number(p.g83Clearance) + ",\n";
  o += "    \"g83_retract_above_r\": " + number(p.g83RetractAboveR) + ",\n";
  o += "    \"arc_radius_tolerance\": " + number(p.arcRadiusTolerance) + ",\n";
  o += "    \"block_delete\": " + (p.blockDeleteEither ? std::string("\"either\"") : boolean(p.blockDelete)) + ",\n";
  o += "    \"max_subprogram_nesting\": " + std::to_string(p.maxSubprogramNesting) + ",\n";
  o += "    \"comp_max_non_plane_blocks\": " + std::to_string(p.compMaxNonPlaneBlocks) + ",\n";
  o += "    \"dwell_p_without_decimal\": " + quoted(dwellName(p.dwellPWithoutDecimal)) + ",\n";
  o += "    \"skip_same_tool_change\": " + quoted(onOffName(p.skipSameToolChange)) + ",\n";
  o += "    \"g76_g77_shift\": " + quoted(shiftName(p.g76G77Shift)) + ",\n";
  o += "    \"coordinate_system\": " + quoted(coordinateName(p.coordinateSystem)) + ",\n";
  o += "    \"g154_selects_work_offset\": " + yesNoText(p.g154SelectsWorkOffset) + ",\n";
  o += "    \"optional_stop\": " + quoted(onOffName(p.optionalStop)) + ",\n";
  o += "    \"g28_cancels_length_offset\": " + yesNoText(p.g28CancelsLengthOffset) + ",\n";
  static const char* const kToolChangeXY[] = {"unset", "stay", "tool_change_position"};
  o += "    \"tool_change_xy\": " + quoted(kToolChangeXY[static_cast<int>(p.toolChangeXY)]) + ",\n";
  static const char* const kPocketPath[] = {"unset", "semicircle_lead_in"};
  o += "    \"circular_pocket_path\": " + quoted(kPocketPath[static_cast<int>(p.circularPocketPath)]) + ",\n";
  // Optional when reading (absent = unset); always written, so a placeholder can name it.
  o += "    \"g53_ignores_length_offset\": " + yesNoText(p.g53IgnoresLengthOffset) + "\n";
  o += "  },\n";
  const MachineTiming& t = f.timing;
  o += "  \"timing\": {\"axis_acceleration\": " + vec(t.axisAcceleration) +
       ", \"tool_change_seconds\": " + number(t.toolChangeSeconds) +
       ", \"spindle_start_seconds\": " + number(t.spindleStartSeconds) +
       ", \"spindle_stop_seconds\": " + number(t.spindleStopSeconds) + "},\n";
  o += "  \"shop_rules\": {\"h_must_match_t\": " + boolean(f.shopRules.hMustMatchT) +
       ", \"d_must_match_t\": " + boolean(f.shopRules.dMustMatchT) +
       // Optional when reading (absent = unset); always written, so a placeholder can name it.
       ", \"positioning_feed\": " +
       (f.shopRules.positioningFeed ? number(*f.shopRules.positioningFeed) : quoted("unset")) + "},\n";
  o += placeholdersText(f.placeholders);
  return o + "}\n";
}

std::string writeJobFile(const JobFile& j) {
  // tools::writeToolLibrary writes the tools sorted by id ("t1" < "t10" < "t2"), not in the
  // order the placeholder paths "tool_library.tools[i]" index (the read file's order, or
  // JobFile::tools): rewrite those paths to the written order.
  std::vector<std::size_t> byId(j.tools.size());
  for (std::size_t i = 0; i < byId.size(); ++i) byId[i] = i;
  std::sort(byId.begin(), byId.end(), [&](std::size_t a, std::size_t b) { return j.tools[a].id < j.tools[b].id; });
  std::vector<std::size_t> writtenOf(j.tools.size());   // JobFile::tools index -> written index
  for (std::size_t k = 0; k < byId.size(); ++k) writtenOf[byId[k]] = k;
  std::vector<std::size_t> pathToWritten;               // placeholder path index -> written index
  if (j.toolFileNumbers.empty()) {
    pathToWritten = writtenOf;
  } else {
    for (int n : j.toolFileNumbers) {
      std::size_t k = 0;
      while (k < j.tools.size() && j.tools[k].number != n) ++k;
      pathToWritten.push_back(k < j.tools.size() ? writtenOf[k] : std::string::npos);   // npos: left unchanged
    }
  }
  std::vector<Placeholder> placeholders = j.placeholders;
  for (Placeholder& p : placeholders) p.field = remapToolField(p.field, pathToWritten);

  std::string o = "{\n";
  o += "  \"schema\": " + quoted(kJobSchema) + ",\n";
  o += "  \"units\": \"mm\",\n";
  o += "  \"description\": " + quoted(j.description) + ",\n";
  o += "  \"machine_id\": " + quoted(j.machineId) + ",\n";
  o += "  \"work_offsets\": {";
  for (std::size_t i = 0; i < j.workOffsets.size(); ++i) {
    o += i ? ",\n" : "\n";
    o += "    " + quoted(j.workOffsets[i].code) + ": " + vec(j.workOffsets[i].value);
  }
  o += j.workOffsets.empty() ? "},\n" : "\n  },\n";
  o += "  \"length_offsets\": " + registersText(j.lengthOffsets) + ",\n";
  o += "  \"diameter_offsets\": " + registersText(j.diameterOffsets) + ",\n";
  o += "  \"tool_library\": " + indent(tools::writeToolLibrary(j.tools), "  ") + ",\n";
  o += "  \"setup_wcs\": " + quoted(j.setupWcs) + ",\n";
  o += "  \"stock\": {\"min\": " + vec(j.stock.min) + ", \"max\": " + vec(j.stock.max) + "},\n";
  o += "  \"fixtures\": [";
  for (std::size_t i = 0; i < j.fixtures.size(); ++i) {
    const FixtureSpec& f = j.fixtures[i];
    o += i ? ",\n" : "\n";
    o += "    {\"name\": " + quoted(f.name) + ", \"kind\": " + quoted(fixtureKindName(f.kind)) +
         ", \"do_not_cut\": true,\n     " + shapeText(f.shape) + "}";
  }
  o += j.fixtures.empty() ? "],\n" : "\n  ],\n";
  o += "  \"subprograms\": [";
  for (std::size_t i = 0; i < j.subprograms.size(); ++i) {
    o += i ? ",\n" : "\n";
    o += "    {\"number\": " + std::to_string(j.subprograms[i].number) + ", \"path\": " + quoted(j.subprograms[i].path) + "}";
  }
  o += j.subprograms.empty() ? "],\n" : "\n  ],\n";
  const ToolLengthReference& t = j.toolLengthReference;
  o += "  \"tool_length_reference\": ";
  switch (t.kind) {
    case ToolLengthReferenceKind::kTableSetter:
      o += "{\"kind\": \"table_setter\", \"setter_top_z\": " + number(t.setterTopZ) + "},\n";
      break;
    case ToolLengthReferenceKind::kReferenceTool:
      o += "{\"kind\": \"reference_tool\", \"tool\": " + std::to_string(t.referenceTool) +
           ", \"gauge_length\": " + number(t.referenceGaugeLength) + "},\n";
      break;
    case ToolLengthReferenceKind::kToolLength: o += "{\"kind\": \"tool_length\"},\n"; break;
  }
  o += "  \"length_check_tolerance\": " + number(j.lengthCheckTolerance) + ",\n";
  o += "  \"g52_at_start\": " + (j.g52AtStart ? vec(*j.g52AtStart) : std::string("\"unset\"")) + ",\n";
  // Optional key: written only when there are boring bars, so other jobs read and write as before.
  if (!j.boringBars.empty()) {
    o += "  \"boring_bars\": [";
    for (std::size_t i = 0; i < j.boringBars.size(); ++i) {
      const BoringBarSpec& b = j.boringBars[i];
      o += i ? ",\n" : "\n";
      o += "    {\"tool\": " + std::to_string(b.tool) + ", \"bar_diameter\": " + number(b.barDiameter) +
           ", \"insert_reach\": " + number(b.insertReach) + ", \"insert_width\": " + number(b.insertWidth) +
           ", \"insert_height\": " + number(b.insertHeight) + ", \"insert_direction_deg\": " +
           (b.insertDirection ? number(radToDeg(*b.insertDirection)) : std::string("\"unset\"")) + "}";
    }
    o += "\n  ],\n";
  }
  o += placeholdersText(placeholders);
  return o + "}\n";
}

}  // namespace cam::sim::setup
