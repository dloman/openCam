// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
// Writers for the hsim machine and job files. Deterministic: fixed key order, shortest
// round-trip numbers, collections in their canonical order.
#include <algorithm>
#include <string>
#include <utility>
#include <vector>

#include "engine/sim/setup/hsim_setup.h"
#include "engine/sim/setup/json_text.h"
#include "engine/sim/setup/v3_dialect.h"
#include "engine/tools/tool_library_file.h"
#include "engine/types/units.h"

namespace cam::sim::setup {
namespace {

using detail::number;
using detail::quoted;
using detail::remapToolField;
using detail::vec;

std::string boolean(bool b) { return b ? "true" : "false"; }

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

std::string settingText(const controller::SettingValue& v) {
  using K = controller::SettingValue::Kind;
  switch (v.kind) {
    case K::kUnset: return "\"unset\"";
    case K::kBool: return boolean(v.boolean);
    case K::kNumber: return number(v.number);
    case K::kText: return quoted(v.text);
  }
  return "";
}

// A version 3 placeholder field as named in the version 4 file.
std::string v4Field(const std::string& field) {
  if (field == "controller") return "controller_profile";
  if (field == "shop_rules.h_must_match_t") return "controller_settings.h_must_match_t";
  const std::string prefix = "controller_profile";
  if (field.rfind(prefix, 0) == 0 && (field.size() == prefix.size() || field[prefix.size()] == '.'))
    return "controller_settings" + field.substr(prefix.size());
  return field;
}

}  // namespace

namespace {

// The version 4 form of a version 3 file, naming the profile `ref` (toVersion4 and the writer).
MachineFile convert(const MachineFile& in, ControllerProfileRef ref) {
  MachineFile f = in;
  f.version = 4;
  f.controllerProfileRef = std::move(ref);
  f.controllerSettings = v3Settings(in);
  f.loadedProfile.reset();
  f.profileLoadError.clear();
  f.rotary.clear();
  for (const Link& l : f.machine.links)
    if (l.joint.type == JointType::kRotary) f.rotary[l.address] = RotaryAxisOptions{};
  f.rapidPath = RapidPath::kUnset;
  for (Placeholder& p : f.placeholders) p.field = v4Field(p.field);
  applyClassicSettingsView(f);
  return f;
}

}  // namespace

Result<MachineFile> toVersion4(const MachineFile& in, const std::string& profilePath) {
  if (in.version != 3) return in;
  if (in.machine.controller != ControllerFamily::kHaas)
    return makeError(ErrorCode::kUnsupported, std::string("hsim.machine/3 means the Haas classic dialect; this file says '") +
                                                  controllerFamilyName(in.machine.controller) +
                                                  "'; convert it to /4 with a controller profile");
  return convert(in, {profilePath, kHaasClassicProfileId});
}

std::string writeMachineFile(const MachineFile& in) {
  if (in.version == 3) {
    if (in.machine.controller == ControllerFamily::kHaas)
      return writeMachineFile(convert(in, {kHaasClassicProfileFile, kHaasClassicProfileId}));
    const std::string id = std::string("unconverted-") + controllerFamilyName(in.machine.controller);
    return writeMachineFile(convert(in, {id + ".controller.json", id}));
  }
  const MachineFile& f = in;
  const MachineDefinition& m = f.machine;
  std::string o = "{\n";
  o += "  \"schema\": " + quoted(kMachineSchema) + ",\n";
  o += "  \"units\": \"mm\",\n";
  o += "  \"id\": " + quoted(f.id) + ",\n";
  o += "  \"name\": " + quoted(m.name) + ",\n";
  o += "  \"description\": " + quoted(f.description) + ",\n";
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
  if (!f.rotary.empty()) {
    o += "  \"rotary\": {";
    bool first = true;
    for (const auto& [addr, r] : f.rotary) {
      o += first ? "\n" : ",\n";
      first = false;
      o += "    " + quoted(addr) + ": {\"interpolation\": " + quoted(rotaryInterpolationName(r.interpolation)) +
           ", \"wrap\": " + quoted(rotaryWrapName(r.wrap)) + "}";
    }
    o += "\n  },\n";
    o += "  \"rapid_path\": " + quoted(rapidPathName(f.rapidPath)) + ",\n";
  }
  o += "  \"controller_profile\": {\"path\": " + quoted(f.controllerProfileRef.path) +
       ", \"id\": " + quoted(f.controllerProfileRef.id) + "},\n";
  o += "  \"controller_settings\": {";
  {
    bool first = true;
    for (const auto& [name, v] : f.controllerSettings) {
      o += first ? "\n" : ",\n";
      first = false;
      o += "    " + quoted(name) + ": " + settingText(v);
    }
    o += f.controllerSettings.empty() ? "},\n" : "\n  },\n";
  }
  const MachineTiming& t = f.timing;
  o += "  \"timing\": {\"axis_acceleration\": " + vec(t.axisAcceleration) +
       ", \"tool_change_seconds\": " + number(t.toolChangeSeconds) +
       ", \"spindle_start_seconds\": " + number(t.spindleStartSeconds) +
       ", \"spindle_stop_seconds\": " + number(t.spindleStopSeconds) + "},\n";
  o += "  \"shop_rules\": {\"d_must_match_t\": " + boolean(f.shopRules.dMustMatchT) +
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
  // Optional key: written only when the pose is given (absent means "unset").
  if (!j.workOffsetPose.empty()) {
    o += "  \"work_offset_pose_deg\": {";
    bool first = true;
    for (const auto& [addr, rad] : j.workOffsetPose) {
      o += (first ? "" : ", ") + quoted(addr) + ": " + number(radToDeg(rad));
      first = false;
    }
    o += "},\n";
  }
  o += placeholdersText(placeholders);
  return o + "}\n";
}

}  // namespace cam::sim::setup
