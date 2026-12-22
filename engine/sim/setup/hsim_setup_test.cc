// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
// Readers and writers for the hsim machine and job files: fixtures load, round trips, and a
// strict error for every kind of bad input, naming the field.
#include <cmath>
#include <string>
#include <vector>

#include "engine/sim/setup/hsim_setup.h"
#include "engine/sim/setup/setup_test_data.h"
#include "engine/testing/cam_test.h"
#include "engine/types/units.h"

using namespace cam;
using namespace cam::sim::setup;
using testdata::jobText;
using testdata::shopMachineText;
using testdata::testMachineText;

namespace {

template <class T>
void expectError(const Result<T>& r, ErrorCode code, const std::string& part, int line) {
  if (r.ok()) {
    testing::reportFailure(__FILE__, line, "expected an error containing '" + part + "'");
    return;
  }
  if (r.error().code != code || r.error().message.find(part) == std::string::npos)
    testing::reportFailure(__FILE__, line,
                           std::string("expected ") + toString(code) + " containing '" + part + "', got " +
                               toString(r.error().code) + ": " + r.error().message);
}
#define EXPECT_MACHINE_ERROR(text, code, part) expectError(parseMachineFile(text), (code), (part), __LINE__)
#define EXPECT_JOB_ERROR(text, code, part) expectError(parseJobFile(text), (code), (part), __LINE__)

// A machine using every shape and a trunnion: rotary joints, continuous C, an STL body.
const char* kTrunnionMachine = R"({
  "schema": "hsim.machine/1", "units": "mm", "id": "trunnion", "name": "test trunnion",
  "controller": "haas", "max_spindle_rpm": 12000, "tool_capacity": 30,
  "capabilities": {"cycles": ["G81"], "cutter_compensation": true, "arcs_ijk_incremental": true,
                   "max_arc_sweep_deg": 180, "tilted_plane": true, "tool_center_point": true,
                   "inverse_time_feed": true},
  "links": [
    {"name": "base", "parent": "", "address": "", "joint": {"type": "fixed"}},
    {"name": "saddle", "parent": "base", "address": "Y",
     "joint": {"type": "linear", "axis": [0, -1, 0], "min": -406, "max": 0, "max_feed": 16500, "rapid_rate": 25400}},
    {"name": "table_x", "parent": "saddle", "address": "X",
     "joint": {"type": "linear", "axis": [-1, 0, 0], "min": -762, "max": 0, "max_feed": 16500, "rapid_rate": 25400}},
    {"name": "cradle", "parent": "table_x", "address": "A",
     "joint": {"type": "rotary", "axis": [1, 0, 0], "origin": [-381, -203, -760], "min_deg": -120, "max_deg": 30,
               "max_feed_deg_per_min": 10000, "rapid_rate_deg_per_min": 18000}},
    {"name": "platter", "parent": "cradle", "address": "C",
     "joint": {"type": "rotary", "axis": [0, 0, 1], "origin": [-381, -203, -610], "continuous": true,
               "max_feed_deg_per_min": 20000, "rapid_rate_deg_per_min": 36000}},
    {"name": "head", "parent": "base", "address": "Z",
     "joint": {"type": "linear", "axis": [0, 0, 1], "min": -508, "max": 0, "max_feed": 16500, "rapid_rate": 25400}}
  ],
  "spindle": {"link": "head", "gauge_point": [0, 0, 0], "tool_direction": [0, 0, -1]},
  "workpiece_link": "platter",
  "kinematic_type": "table_table",
  "bodies": [
    {"name": "platter", "link": "platter", "shape": "cylinder", "base_center": [-381, -203, -640],
     "axis": [0, 0, 1], "radius": 100, "length": 30},
    {"name": "cradle", "link": "cradle", "shape": "stl", "path": "meshes/cradle.stl",
     "placement": {"origin": [-381, -203, -760], "x": [0, 1, 0], "y": [-1, 0, 0]}},
    {"name": "spindle_nose", "link": "head", "shape": "box", "min": [-70, -70, 0], "max": [70, 70, 120]}
  ],
  "controller_profile": {"control": "test", "power_up_units": "mm", "d_offset_measure": "radius",
    "comp_startup": "type_b", "comp_style": "fanuc", "g73_retract": 0.25, "g83_clearance": 0.75,
    "g83_retract_above_r": 0.1, "arc_radius_tolerance": 0.01,
    "block_delete": false, "max_subprogram_nesting": 3, "comp_max_non_plane_blocks": 2,
    "dwell_p_without_decimal": "seconds"},
  "shop_rules": {"h_must_match_t": false, "d_must_match_t": true},
  "placeholders": [{"field": "links[3].joint.origin", "note": "pivot not measured"}]
})";

bool sameJoint(const Joint& a, const Joint& b) {
  auto near = [](double x, double y) { return std::abs(x - y) <= 1e-12 * std::max(1.0, std::abs(x)); };
  return a.type == b.type && a.axis == b.axis && a.origin == b.origin && near(a.min, b.min) && near(a.max, b.max) &&
         a.continuous == b.continuous && near(a.maxFeed, b.maxFeed) && near(a.rapidRate, b.rapidRate);
}

void expectSameMachine(const MachineFile& a, const MachineFile& b) {
  CAM_EXPECT(a.id == b.id);
  CAM_EXPECT(a.description == b.description);
  CAM_EXPECT(a.machine.name == b.machine.name);
  CAM_EXPECT(a.machine.controller == b.machine.controller);
  CAM_EXPECT(a.machine.maxSpindleRpm == b.machine.maxSpindleRpm);
  CAM_EXPECT(a.machine.toolCapacity == b.machine.toolCapacity);
  CAM_EXPECT(a.machine.capabilities.cycles == b.machine.capabilities.cycles);
  CAM_EXPECT_NEAR(a.machine.capabilities.maxArcSweepRad, b.machine.capabilities.maxArcSweepRad, 1e-12);
  CAM_EXPECT(a.machine.capabilities.tiltedPlane == b.machine.capabilities.tiltedPlane);
  CAM_EXPECT(a.machine.capabilities.toolCenterPoint == b.machine.capabilities.toolCenterPoint);
  CAM_EXPECT(a.machine.capabilities.inverseTimeFeed == b.machine.capabilities.inverseTimeFeed);
  CAM_ASSERT(a.machine.links.size() == b.machine.links.size());
  for (std::size_t i = 0; i < a.machine.links.size(); ++i) {
    CAM_EXPECT(a.machine.links[i].name == b.machine.links[i].name);
    CAM_EXPECT(a.machine.links[i].parent == b.machine.links[i].parent);
    CAM_EXPECT(a.machine.links[i].address == b.machine.links[i].address);
    CAM_EXPECT(sameJoint(a.machine.links[i].joint, b.machine.links[i].joint));
  }
  CAM_EXPECT(a.machine.x.min == b.machine.x.min && a.machine.z.rapidRate == b.machine.z.rapidRate);
  CAM_EXPECT(a.machine.spindle.link == b.machine.spindle.link);
  CAM_EXPECT(a.machine.spindle.gaugePoint == b.machine.spindle.gaugePoint);
  CAM_EXPECT(a.machine.spindle.toolDirection == b.machine.spindle.toolDirection);
  CAM_EXPECT(a.machine.workpieceLink == b.machine.workpieceLink);
  CAM_EXPECT(a.machine.kinematicType == b.machine.kinematicType);
  CAM_EXPECT(a.machine.toolChangePosition == b.machine.toolChangePosition);
  CAM_ASSERT(a.bodies.size() == b.bodies.size());
  for (std::size_t i = 0; i < a.bodies.size(); ++i) {
    const Shape& s = a.bodies[i].shape;
    const Shape& t = b.bodies[i].shape;
    CAM_EXPECT(a.bodies[i].name == b.bodies[i].name && a.bodies[i].link == b.bodies[i].link);
    CAM_EXPECT(s.kind == t.kind && s.box.min == t.box.min && s.box.max == t.box.max);
    CAM_EXPECT(s.baseCenter == t.baseCenter && s.axis == t.axis && s.radius == t.radius && s.length == t.length);
    CAM_EXPECT(s.stlPath == t.stlPath && s.placement.origin == t.placement.origin && s.placement.x == t.placement.x &&
               s.placement.y == t.placement.y);
  }
  const ControllerProfile &p = a.profile, &q = b.profile;
  CAM_EXPECT(p.control == q.control && p.powerUpUnits == q.powerUpUnits && p.dOffsetMeasure == q.dOffsetMeasure &&
             p.compStartup == q.compStartup && p.compStyle == q.compStyle && p.g73Retract == q.g73Retract &&
             p.g83Clearance == q.g83Clearance && p.g83RetractAboveR == q.g83RetractAboveR &&
             p.arcRadiusTolerance == q.arcRadiusTolerance && p.blockDelete == q.blockDelete &&
             p.maxSubprogramNesting == q.maxSubprogramNesting && p.compMaxNonPlaneBlocks == q.compMaxNonPlaneBlocks &&
             p.dwellPWithoutDecimal == q.dwellPWithoutDecimal);
  CAM_EXPECT(a.shopRules.hMustMatchT == b.shopRules.hMustMatchT && a.shopRules.dMustMatchT == b.shopRules.dMustMatchT);
  CAM_ASSERT(a.placeholders.size() == b.placeholders.size());
  for (std::size_t i = 0; i < a.placeholders.size(); ++i)
    CAM_EXPECT(a.placeholders[i].field == b.placeholders[i].field && a.placeholders[i].note == b.placeholders[i].note);
}

void expectSameJob(const JobFile& a, const JobFile& b) {
  CAM_EXPECT(a.description == b.description);
  CAM_EXPECT(a.machineId == b.machineId);
  CAM_ASSERT(a.workOffsets.size() == b.workOffsets.size());
  for (std::size_t i = 0; i < a.workOffsets.size(); ++i)
    CAM_EXPECT(a.workOffsets[i].code == b.workOffsets[i].code && a.workOffsets[i].value == b.workOffsets[i].value);
  auto sameRegs = [](const std::map<int, OffsetRegister>& x, const std::map<int, OffsetRegister>& y) {
    if (x.size() != y.size()) return false;
    for (const auto& [n, r] : x) {
      auto it = y.find(n);
      if (it == y.end() || it->second.geometry != r.geometry || it->second.wear != r.wear) return false;
    }
    return true;
  };
  CAM_EXPECT(sameRegs(a.lengthOffsets, b.lengthOffsets));
  CAM_EXPECT(sameRegs(a.diameterOffsets, b.diameterOffsets));
  CAM_ASSERT(a.tools.size() == b.tools.size());
  for (std::size_t i = 0; i < a.tools.size(); ++i) {
    const Tool &s = a.tools[i], &t = b.tools[i];
    CAM_EXPECT(s.id == t.id && s.number == t.number && s.description == t.description);
    CAM_EXPECT(s.assembly.cutter.shape == t.assembly.cutter.shape);
    CAM_EXPECT(s.assembly.cutter.diameter == t.assembly.cutter.diameter);
    CAM_EXPECT(s.assembly.cutter.fluteLength == t.assembly.cutter.fluteLength);
    CAM_EXPECT(s.assembly.cutter.shankDiameter == t.assembly.cutter.shankDiameter);
    CAM_EXPECT(s.assembly.cutter.overallLength == t.assembly.cutter.overallLength);
    CAM_EXPECT_NEAR(s.assembly.cutter.tipAngle, t.assembly.cutter.tipAngle, 1e-12);
    CAM_EXPECT(s.assembly.stickOut == t.assembly.stickOut && s.assembly.gaugeLength == t.assembly.gaugeLength);
    CAM_EXPECT(s.assembly.holder.name == t.assembly.holder.name);
    CAM_EXPECT(s.assembly.holder.profile.size() == t.assembly.holder.profile.size());
  }
  CAM_EXPECT(a.setupWcs == b.setupWcs);
  CAM_EXPECT(a.stock.min == b.stock.min && a.stock.max == b.stock.max);
  CAM_ASSERT(a.fixtures.size() == b.fixtures.size());
  for (std::size_t i = 0; i < a.fixtures.size(); ++i) {
    CAM_EXPECT(a.fixtures[i].name == b.fixtures[i].name && a.fixtures[i].kind == b.fixtures[i].kind);
    CAM_EXPECT(a.fixtures[i].shape.kind == b.fixtures[i].shape.kind);
    CAM_EXPECT(a.fixtures[i].shape.box.min == b.fixtures[i].shape.box.min);
    CAM_EXPECT(a.fixtures[i].shape.box.max == b.fixtures[i].shape.box.max);
    CAM_EXPECT(a.fixtures[i].shape.radius == b.fixtures[i].shape.radius);
  }
  CAM_ASSERT(a.subprograms.size() == b.subprograms.size());
  for (std::size_t i = 0; i < a.subprograms.size(); ++i)
    CAM_EXPECT(a.subprograms[i].number == b.subprograms[i].number && a.subprograms[i].path == b.subprograms[i].path);
}

void machineRoundTrip(const std::string& text) {
  auto first = parseMachineFile(text);
  CAM_ASSERT(first.ok());
  const std::string written = writeMachineFile(first.value());
  auto second = parseMachineFile(written);
  if (!second.ok()) testing::reportFailure(__FILE__, __LINE__, second.error().message + "\n" + written);
  CAM_ASSERT(second.ok());
  expectSameMachine(first.value(), second.value());
  CAM_EXPECT(writeMachineFile(second.value()) == written);  // writer is a fixed point
}

void jobRoundTrip(const std::string& text) {
  auto first = parseJobFile(text);
  if (!first.ok()) testing::reportFailure(__FILE__, __LINE__, first.error().message);
  CAM_ASSERT(first.ok());
  const std::string written = writeJobFile(first.value());
  auto second = parseJobFile(written);
  if (!second.ok()) testing::reportFailure(__FILE__, __LINE__, second.error().message + "\n" + written);
  CAM_ASSERT(second.ok());
  expectSameJob(first.value(), second.value());
  CAM_EXPECT(writeJobFile(second.value()) == written);
}

}  // namespace

// --- fixtures ----------------------------------------------------------------------------------

CAM_TEST(HsimSetup, TestMachineLoads) {
  auto r = parseMachineFile(testMachineText());
  if (!r.ok()) testing::reportFailure(__FILE__, __LINE__, r.error().message);
  CAM_ASSERT(r.ok());
  const MachineFile& f = r.value();
  CAM_EXPECT(f.id == "test-vmc-synthetic");
  CAM_EXPECT(hasKinematics(f.machine));
  CAM_EXPECT(f.machine.kinematicType == KinematicType::kThreeAxis);
  // x/y/z come from the joints addressed X/Y/Z.
  CAM_EXPECT(f.machine.x.min == -762.0 && f.machine.x.max == 0.0 && f.machine.x.rapidRate == 25400.0);
  CAM_EXPECT(f.machine.y.min == -406.0 && f.machine.z.min == -508.0 && f.machine.z.maxFeed == 16500.0);
  CAM_EXPECT(f.profile.dOffsetMeasure == sim::DOffsetMeasure::kDiameter);
  CAM_EXPECT(f.profile.compStartup == sim::CompStartup::kTypeA);
  CAM_EXPECT(f.profile.g83Clearance == 1.0 && f.profile.g73Retract == 0.5);
  CAM_EXPECT(f.profile.dwellPWithoutDecimal == DwellPWithoutDecimal::kMilliseconds);
  CAM_EXPECT(f.shopRules.hMustMatchT && f.shopRules.dMustMatchT);
  CAM_EXPECT(f.placeholders.empty());
  CAM_ASSERT(f.machine.bodies.size() == 1);
  CAM_EXPECT(f.machine.bodies[0].mesh.triangleCount() == 4u * kCylinderSides);
  CAM_EXPECT(f.machine.toolChangePosition.has_value());
}

CAM_TEST(HsimSetup, ShopMachinePlaceholdersAndControlSettings) {
  auto r = parseMachineFile(shopMachineText());
  if (!r.ok()) testing::reportFailure(__FILE__, __LINE__, r.error().message);
  CAM_ASSERT(r.ok());
  const MachineFile& f = r.value();
  CAM_EXPECT(f.id == "shop-haas-vmc");
  CAM_EXPECT(hasKinematics(f.machine));
  CAM_EXPECT(f.placeholders.size() >= 30);
  // Settings read off the shop's control (photos of the settings pages, 2026-12-21), converted
  // from inch to mm.
  CAM_EXPECT(f.profile.powerUpUnits == Units::kInch);                      // Setting 9
  CAM_EXPECT(f.profile.dOffsetMeasure == sim::DOffsetMeasure::kDiameter);  // Setting 40
  CAM_EXPECT(f.profile.compStartup == sim::CompStartup::kTypeA);           // Setting 43
  CAM_EXPECT(f.profile.compStyle == CompStyle::kFanuc);                    // Setting 58
  CAM_EXPECT_NEAR(f.profile.g73Retract, 0.254, 1e-12);                     // Setting 22: 0.0100 in
  CAM_EXPECT_NEAR(f.profile.g83RetractAboveR, 0.12954, 1e-12);             // Setting 52: 0.0051 in
  CAM_EXPECT(f.shopRules.hMustMatchT);                                      // Setting 15
  // Settings not seen yet stay unset, not guessed.
  CAM_EXPECT(f.profile.dwellPWithoutDecimal == DwellPWithoutDecimal::kUnset);
  // Every travel limit and every body dimension is marked.
  for (const char* field : {"links[1].joint.min", "links[1].joint.max", "links[2].joint.min", "links[2].joint.max",
                            "links[3].joint.min", "links[3].joint.max", "bodies[0].min", "bodies[0].max",
                            "bodies[1].radius", "bodies[1].length", "bodies[2].min", "bodies[2].max",
                            "tool_change_position", "max_spindle_rpm", "tool_capacity"}) {
    bool found = false;
    for (const Placeholder& p : f.placeholders) found = found || p.field == field;
    if (!found) testing::reportFailure(__FILE__, __LINE__, std::string("not marked PLACEHOLDER: ") + field);
  }
}

CAM_TEST(HsimSetup, ConvertedV9JobsLoad) {
  for (const char* name : {"vise_basic", "vise_tall", "clamps_plate"}) {
    auto r = parseJobFile(jobText(name));
    if (!r.ok()) testing::reportFailure(__FILE__, __LINE__, std::string(name) + ": " + r.error().message);
    CAM_ASSERT(r.ok());
    CAM_EXPECT(r.value().machineId == "test-vmc-synthetic");
    CAM_EXPECT(r.value().setupWcs == "G54");
    CAM_EXPECT(!r.value().tools.empty());
    CAM_EXPECT(!r.value().fixtures.empty());
  }
  auto basic = parseJobFile(jobText("vise_basic"));
  CAM_ASSERT(basic.ok());
  const JobFile& j = basic.value();
  CAM_EXPECT(j.workOffsets.size() == 1 && j.workOffsets[0].value == (Vec3{-350.0, -200.0, -400.0}));
  CAM_EXPECT(j.lengthOffsets.at(3).total() == 115.0 && j.diameterOffsets.at(11).total() == 3.0);
  CAM_ASSERT(j.tools.size() == 5);
  CAM_EXPECT(j.tools[0].number == 1 && j.tools[4].number == 11);  // sorted by T
  const Tool* t2 = findTool(j, 2);
  CAM_ASSERT(t2 != nullptr);
  CAM_EXPECT(t2->assembly.cutter.shape == CutterShape::kSpotDrill);
  CAM_EXPECT_NEAR(t2->assembly.cutter.tipAngle, degToRad(90.0), 1e-15);
  CAM_EXPECT(t2->assembly.cutter.fluteLength == 15.0 && t2->assembly.gaugeLength == 90.0);
  CAM_EXPECT(t2->assembly.holder.profile.size() == 4);
  CAM_EXPECT(j.stock.min == (Vec3{0, 0, -20}) && j.stock.max == (Vec3{100, 60, 0}));
  CAM_ASSERT(j.fixtures.size() == 6);
  CAM_EXPECT(j.fixtures[0].name == "fixed jaw" && j.fixtures[0].kind == FixtureKind::kViseJaw);
  CAM_EXPECT(j.fixtures[5].kind == FixtureKind::kTable);
}

// --- round trips ---------------------------------------------------------------------------------

CAM_TEST(HsimSetup, MachineRoundTrip) {
  machineRoundTrip(testMachineText());
  machineRoundTrip(shopMachineText());
  machineRoundTrip(kTrunnionMachine);
}

CAM_TEST(HsimSetup, JobRoundTrip) {
  jobRoundTrip(jobText("vise_basic"));
  jobRoundTrip(jobText("vise_tall"));
  jobRoundTrip(jobText("clamps_plate"));
  // Several work offsets in canonical order, wear, cylinders, subprograms.
  std::string text = jobText("clamps_plate");
  text = REPLACE(text, R"("G54": [-350.0, -200.0, -400.0])",
                 R"("G154 P12": [-1, -2, -3], "G55": [-300, -150, -390], "G54": [-350.0, -200.0, -400.0])");
  text = REPLACE(text, R"("1": {"geometry": 95.0, "wear": 0.0})", R"("1": {"geometry": 95.0, "wear": -0.125})");
  text = REPLACE(text, R"("subprograms": [])", R"("subprograms": [{"number": 2000, "path": "O2000.nc"}, {"number": 1000, "path": "O1000.nc"}])");
  text = REPLACE(text, R"({"name": "table", "kind": "table", "do_not_cut": true, "shape": "box", "min": [-300.0, -150.0, -60.0], "max": [400.0, 210.0, -20.0]})",
                 R"({"name": "table", "kind": "table", "do_not_cut": true, "shape": "box", "min": [-300.0, -150.0, -60.0], "max": [400.0, 210.0, -20.0]},
    {"name": "stop pin", "kind": "plate", "do_not_cut": true, "shape": "cylinder", "base_center": [-10, 30, -20], "axis": [0, 0, 1], "radius": 4, "length": 15})");
  auto r = parseJobFile(text);
  CAM_ASSERT(r.ok());
  CAM_ASSERT(r.value().workOffsets.size() == 3);
  CAM_EXPECT(r.value().workOffsets[0].code == "G54" && r.value().workOffsets[1].code == "G55" &&
             r.value().workOffsets[2].code == "G154 P12");
  CAM_EXPECT(r.value().lengthOffsets.at(1).total() == 94.875);
  CAM_EXPECT(r.value().subprograms[0].number == 1000);
  CAM_EXPECT(r.value().fixtures.back().shape.kind == ShapeKind::kCylinder);
  jobRoundTrip(text);
}

// --- machine file errors ---------------------------------------------------------------------------

CAM_TEST(HsimSetupErrors, MachineFile) {
  const std::string m = testMachineText();
  EXPECT_MACHINE_ERROR("[1, 2]", ErrorCode::kParse, "machine: expected a JSON object");
  EXPECT_MACHINE_ERROR("{", ErrorCode::kParse, "machine:");
  EXPECT_MACHINE_ERROR(REPLACE(m, "hsim.machine/1", "hsim.machine/2"), ErrorCode::kUnsupported, "machine: schema");
  EXPECT_MACHINE_ERROR(REPLACE(m, R"("units": "mm")", R"("units": "inch")"), ErrorCode::kUnsupported, "machine: units");
  // Unknown keys, at the root and deep inside.
  EXPECT_MACHINE_ERROR(REPLACE(m, R"("tool_capacity": 20,)", R"("tool_capacity": 20, "tool_capacty": 20,)"),
                       ErrorCode::kParse, "machine: tool_capacty: unknown field");
  EXPECT_MACHINE_ERROR(REPLACE(m, R"("axis": [0, -1, 0], "min": -406,)", R"("axis": [0, -1, 0], "origin": [0, 0, 0], "min": -406,)"),
                       ErrorCode::kParse, "machine: links[1].joint.origin: unknown field");
  EXPECT_MACHINE_ERROR(REPLACE(m, R"("block_delete": true,)", R"("block_delete": true, "blockDelete": true,)"),
                       ErrorCode::kParse, "controller_profile.blockDelete: unknown field");
  // Missing required fields.
  EXPECT_MACHINE_ERROR(REPLACE(m, R"("workpiece_link": "table",)", ""), ErrorCode::kParse,
                       "machine: workpiece_link: missing (required)");
  EXPECT_MACHINE_ERROR(REPLACE(m, R"("block_delete": true,)", ""), ErrorCode::kParse,
                       "machine: controller_profile.block_delete: missing");
  EXPECT_MACHINE_ERROR(REPLACE(m, R"(, "rapid_rate": 25400}},
    {"name": "table")", R"(}},
    {"name": "table")"), ErrorCode::kParse, "machine: links[1].joint.rapid_rate: missing");
  EXPECT_MACHINE_ERROR(REPLACE(m, R"("placeholders": [])", R"("placeholders_": [])"), ErrorCode::kParse,
                       "placeholders: missing");
  // Duplicate keys.
  EXPECT_MACHINE_ERROR(REPLACE(m, R"("tool_capacity": 20,)", R"("tool_capacity": 20, "tool_capacity": 24,)"),
                       ErrorCode::kParse, "duplicate key \"tool_capacity\"");
  // Wrong types and out-of-range values.
  EXPECT_MACHINE_ERROR(REPLACE(m, R"("tool_capacity": 20,)", R"("tool_capacity": "20",)"), ErrorCode::kParse,
                       "machine: tool_capacity: expected an integer");
  EXPECT_MACHINE_ERROR(REPLACE(m, R"("tool_capacity": 20,)", R"("tool_capacity": 0,)"), ErrorCode::kInvalidArgument,
                       "machine: tool_capacity: out of range");
  EXPECT_MACHINE_ERROR(REPLACE(m, R"("max_spindle_rpm": 12000,)", R"("max_spindle_rpm": 1e999,)"),
                       ErrorCode::kParse, "number out of range");  // JSON parser refuses non-finite
  EXPECT_MACHINE_ERROR(REPLACE(m, R"("g73_retract": 0.5,)", R"("g73_retract": 0,)"), ErrorCode::kInvalidArgument,
                       "controller_profile.g73_retract: must be > 0");
  EXPECT_MACHINE_ERROR(REPLACE(m, R"("max_subprogram_nesting": 4,)", R"("max_subprogram_nesting": 4.5,)"),
                       ErrorCode::kParse, "max_subprogram_nesting: expected an integer");
  EXPECT_MACHINE_ERROR(REPLACE(m, R"("block_delete": true,)", R"("block_delete": 1,)"), ErrorCode::kParse,
                       "block_delete: expected true or false");
  EXPECT_MACHINE_ERROR(REPLACE(m, R"("kinematic_type": "three_axis")", R"("kinematic_type": "five_axis")"),
                       ErrorCode::kInvalidArgument, "kinematic_type: unknown value \"five_axis\"");
  EXPECT_MACHINE_ERROR(REPLACE(m, R"("d_offset_measure": "diameter")", R"("d_offset_measure": "Diameter")"),
                       ErrorCode::kInvalidArgument, "d_offset_measure: unknown value");
  EXPECT_MACHINE_ERROR(REPLACE(m, R"("axis": [0, -1, 0])", R"("axis": [0, -0.5, 0])"), ErrorCode::kInvalidArgument,
                       "links[1].joint.axis: must be a unit vector");
  EXPECT_MACHINE_ERROR(REPLACE(m, R"("min": -406, "max": 0)", R"("min": 10, "max": 0)"), ErrorCode::kInvalidArgument,
                       "links[1].joint.min: must not exceed max");
  EXPECT_MACHINE_ERROR(REPLACE(m, R"("radius": 70)", R"("radius": -70)"), ErrorCode::kInvalidArgument,
                       "bodies[0].radius: out of range");
  EXPECT_MACHINE_ERROR(REPLACE(m, R"("shape": "cylinder")", R"("shape": "sphere")"), ErrorCode::kInvalidArgument,
                       "bodies[0].shape: unknown value");
  // Tree rules from validate() (RFC 0007).
  EXPECT_MACHINE_ERROR(REPLACE(m, R"("workpiece_link": "table")", R"("workpiece_link": "head")"),
                       ErrorCode::kInvalidArgument, "must differ");
  EXPECT_MACHINE_ERROR(REPLACE(m, R"("name": "head", "parent": "base")", R"("name": "head", "parent": "ram")"),
                       ErrorCode::kInvalidArgument, "missing parent \"ram\"");
  // hsim needs X, Y and Z.
  EXPECT_MACHINE_ERROR(REPLACE(m, R"("address": "X")", R"("address": "W")"), ErrorCode::kInvalidArgument,
                       "no linear joint addressed X");
  // Placeholders must name a field of the file.
  EXPECT_MACHINE_ERROR(REPLACE(m, R"("placeholders": [])", R"("placeholders": [{"field": "links[9].joint.min", "note": ""}])"),
                       ErrorCode::kInvalidArgument, "placeholders[0].field: \"links[9].joint.min\" is not a field");
  EXPECT_MACHINE_ERROR(REPLACE(m, R"("placeholders": [])", R"("placeholders": [{"field": "spindle.gauge_pt", "note": ""}])"),
                       ErrorCode::kInvalidArgument, "is not a field");
  EXPECT_MACHINE_ERROR(REPLACE(m, R"("placeholders": [])",
                               R"("placeholders": [{"field": "name", "note": ""}, {"field": "name", "note": "again"}])"),
                       ErrorCode::kInvalidArgument, "duplicate placeholder");
  CAM_EXPECT(parseMachineFile(REPLACE(m, R"("placeholders": [])",
                                      R"("placeholders": [{"field": "links[2].joint.axis", "note": "jog it"}])")).ok());

  // Rotary joints: degrees keys only; continuous has no limits.
  const std::string t = kTrunnionMachine;
  EXPECT_MACHINE_ERROR(REPLACE(t, R"("continuous": true,)", R"("continuous": true, "min_deg": 0,)"), ErrorCode::kParse,
                       "links[4].joint.min_deg: unknown field");
  EXPECT_MACHINE_ERROR(REPLACE(t, R"("min_deg": -120, "max_deg": 30,)", R"("min": -2, "max": 0.5,)"), ErrorCode::kParse,
                       "links[3].joint.min_deg: missing");
  EXPECT_MACHINE_ERROR(REPLACE(t, R"("placement": {"origin": [-381, -203, -760], "x": [0, 1, 0], "y": [-1, 0, 0]})",
                               R"("placement": {"origin": [-381, -203, -760], "x": [0, 1, 0], "y": [0, 1, 0]})"),
                       ErrorCode::kInvalidArgument, "bodies[1].placement: x and y must be orthogonal");
  EXPECT_MACHINE_ERROR(REPLACE(t, R"("kinematic_type": "table_table")", R"("kinematic_type": "head_head")"),
                       ErrorCode::kInvalidArgument, "head-head");
}

// --- job file errors ----------------------------------------------------------------------------------

CAM_TEST(HsimSetupErrors, JobFile) {
  const std::string j = jobText("vise_basic");
  EXPECT_JOB_ERROR(REPLACE(j, "hsim.job/1", "hsim.setup/0-provisional"), ErrorCode::kUnsupported, "job: schema");
  EXPECT_JOB_ERROR(REPLACE(j, R"("setup_wcs": "G54",)", R"("setup_wcs": "G54", "setupWcs": "G54",)"), ErrorCode::kParse,
                   "job: setupWcs: unknown field");
  EXPECT_JOB_ERROR(REPLACE(j, R"("machine_id": "test-vmc-synthetic",)", ""), ErrorCode::kParse,
                   "job: machine_id: missing (required)");
  EXPECT_JOB_ERROR(REPLACE(j, R"("subprograms": [])", R"("subs": [])"), ErrorCode::kParse, "job: subprograms: missing");
  // Work offsets.
  EXPECT_JOB_ERROR(REPLACE(j, R"("G54": [)", R"("G60": [)"), ErrorCode::kInvalidArgument,
                   "job: work_offsets.G60: unknown work offset");
  EXPECT_JOB_ERROR(REPLACE(j, R"("G54": [)", R"("G154 P100": [)"), ErrorCode::kInvalidArgument,
                   "work_offsets.G154 P100: unknown work offset");
  EXPECT_JOB_ERROR(REPLACE(j, R"("G54": [-350.0, -200.0, -400.0])", R"("G54": [-350.0, -200.0])"), ErrorCode::kParse,
                   "work_offsets.G54: expected [x, y, z]");
  EXPECT_JOB_ERROR(REPLACE(j, R"("G54": [-350.0, -200.0, -400.0])", R"("G54": [-350.0, -200.0, -400.0], "G54": [0, 0, 0])"),
                   ErrorCode::kParse, "duplicate key \"G54\"");
  EXPECT_JOB_ERROR(REPLACE(j, R"("setup_wcs": "G54")", R"("setup_wcs": "G55")"), ErrorCode::kInvalidArgument,
                   "setup_wcs: \"G55\" is not in work_offsets");
  // H and D tables.
  EXPECT_JOB_ERROR(REPLACE(j, R"("5": {"geometry": 60.0, "wear": 0.0})", R"("201": {"geometry": 60.0, "wear": 0.0})"),
                   ErrorCode::kInvalidArgument, "length_offsets.201: register must be an integer 1..200");
  EXPECT_JOB_ERROR(REPLACE(j, R"("5": {"geometry": 60.0, "wear": 0.0})", R"("05": {"geometry": 60.0, "wear": 0.0})"),
                   ErrorCode::kInvalidArgument, "length_offsets.05: register must be");
  EXPECT_JOB_ERROR(REPLACE(j, R"("5": {"geometry": 60.0, "wear": 0.0})", R"("0": {"geometry": 60.0, "wear": 0.0})"),
                   ErrorCode::kInvalidArgument, "length_offsets.0: register must be");
  EXPECT_JOB_ERROR(REPLACE(j, R"("3": {"geometry": 6.8, "wear": 0.0})", R"("3": {"geometry": 6.8})"), ErrorCode::kParse,
                   "job: diameter_offsets.3.wear: missing");
  EXPECT_JOB_ERROR(REPLACE(j, R"("3": {"geometry": 6.8, "wear": 0.0})", R"("3": {"geometry": 6.8, "wear": 0.0, "radius": 3.4})"),
                   ErrorCode::kParse, "diameter_offsets.3.radius: unknown field");
  EXPECT_JOB_ERROR(REPLACE(j, R"("11": {"geometry": 75.0, "wear": 0.0})", R"("11": {"geometry": 75.0, "wear": 0.0}, "11": {"geometry": 1, "wear": 0})"),
                   ErrorCode::kParse, "duplicate key \"11\"");
  EXPECT_JOB_ERROR(REPLACE(j, R"("11": {"geometry": 75.0, "wear": 0.0})", R"("11": {"geometry": 7500.0, "wear": 0.0})"),
                   ErrorCode::kInvalidArgument, "length_offsets.11.geometry: out of range");
  // Tools: flute length required, sane geometry, unique T.
  EXPECT_JOB_ERROR(REPLACE(j, R"("flute_length": 22.0, )", ""), ErrorCode::kParse,
                   "job: tool_library.tools[0].cutter.flute_length: missing (required: non-flute contact depends on it)");
  EXPECT_JOB_ERROR(REPLACE(j, R"("flute_length": 22.0,)", R"("flute_length": 0,)"), ErrorCode::kInvalidArgument,
                   "tool_library.tools[0].cutter.flute_length: must be > 0");
  EXPECT_JOB_ERROR(REPLACE(j, R"("flute_length": 22.0,)", R"("flute_length": 80.0,)"), ErrorCode::kInvalidArgument,
                   "tool_library.tools[0].cutter.flute_length: exceeds overall_length");
  EXPECT_JOB_ERROR(REPLACE(j, R"("shank_diameter": 6.0, )", ""), ErrorCode::kParse,
                   "tool_library.tools[4].cutter.shank_diameter: missing");
  EXPECT_JOB_ERROR(REPLACE(j, R"("stick_out": 35.0, "gauge_length": 95.0)", R"("gauge_length": 95.0)"), ErrorCode::kParse,
                   "tool_library.tools[0].stick_out: missing");
  EXPECT_JOB_ERROR(REPLACE(j, R"("stick_out": 35.0, "gauge_length": 95.0)", R"("stick_out": 35.0, "gauge_length": 30.0)"),
                   ErrorCode::kInvalidArgument, "tool_library.tools[0].gauge_length: is less than stick_out");
  EXPECT_JOB_ERROR(REPLACE(j, R"("stick_out": 15.0)", R"("stick_out": 55.0)"), ErrorCode::kInvalidArgument,
                   "tool_library.tools[4].stick_out: exceeds the cutter's overall_length");
  EXPECT_JOB_ERROR(REPLACE(j, R"("id": "t2", "number": 2,)", R"("id": "t2", "number": 1,)"), ErrorCode::kInvalidArgument,
                   "tool_library.tools[1].number: duplicate tool number T1");
  EXPECT_JOB_ERROR(REPLACE(j, R"("id": "t2", "number": 2,)", R"("id": "t2",)"), ErrorCode::kParse,
                   "tool_library.tools[1].number: missing");
  EXPECT_JOB_ERROR(REPLACE(j, R"("id": "t2", "number": 2,)", R"("id": "t2", "number": 1000,)"), ErrorCode::kInvalidArgument,
                   "tool_library.tools[1].number: out of range");
  EXPECT_JOB_ERROR(REPLACE(j, R"("shank_diameter": 6.0,)", R"("shank_diameter": 6.0, "neck_diameter": 2.9,)"),
                   ErrorCode::kParse, "job: tool_library: tools[4].cutter.neck_diameter: unknown field");
  EXPECT_JOB_ERROR(REPLACE(j, R"("schema": "cam.tools/1")", R"("schema": "cam.tools/9")"), ErrorCode::kUnsupported,
                   "job: tool_library: unsupported tool library schema");
  // Stock and fixtures.
  EXPECT_JOB_ERROR(REPLACE(j, R"("stock": {"min": [0.0, 0.0, -20.0], "max": [100.0, 60.0, 0.0]})",
                           R"("stock": {"min": [0.0, 0.0, -20.0], "max": [100.0, 0.0, 0.0]})"),
                   ErrorCode::kInvalidArgument, "job: stock.max: must exceed min");
  EXPECT_JOB_ERROR(REPLACE(j, R"({"name": "moving jaw", "kind": "vise_jaw", "do_not_cut": true,)",
                           R"({"name": "moving jaw", "kind": "vise_jaw", "do_not_cut": false,)"),
                   ErrorCode::kUnsupported, "fixtures[1].do_not_cut: must be true");
  EXPECT_JOB_ERROR(REPLACE(j, R"({"name": "moving jaw", "kind": "vise_jaw", "do_not_cut": true,)",
                           R"({"name": "moving jaw", "kind": "vise_jaw",)"),
                   ErrorCode::kParse, "fixtures[1].do_not_cut: missing");
  EXPECT_JOB_ERROR(REPLACE(j, R"("name": "moving jaw")", R"("name": "fixed jaw")"), ErrorCode::kInvalidArgument,
                   "fixtures[1].name: duplicate fixture name");
  EXPECT_JOB_ERROR(REPLACE(j, R"("name": "moving jaw", "kind": "vise_jaw")", R"("name": "moving jaw", "kind": "soft_jaw")"),
                   ErrorCode::kInvalidArgument, "fixtures[1].kind: unknown value \"soft_jaw\"");
  EXPECT_JOB_ERROR(REPLACE(j, R"("name": "moving jaw", "kind": "vise_jaw", "do_not_cut": true, "shape": "box")",
                           R"("name": "moving jaw", "kind": "vise_jaw", "do_not_cut": true, "shape": "stl")"),
                   ErrorCode::kUnsupported, "fixtures[1].shape: \"stl\" is not supported here");
  // Subprograms.
  EXPECT_JOB_ERROR(REPLACE(j, R"("subprograms": [])",
                           R"("subprograms": [{"number": 1000, "path": "a.nc"}, {"number": 1000, "path": "b.nc"}])"),
                   ErrorCode::kInvalidArgument, "subprograms[1].number: duplicate subprogram O1000");
  EXPECT_JOB_ERROR(REPLACE(j, R"("subprograms": [])", R"("subprograms": [{"number": 1000, "path": ""}])"),
                   ErrorCode::kInvalidArgument, "subprograms[0].path: must not be empty");
}

// --- shapes and STL bodies ------------------------------------------------------------------------------

CAM_TEST(HsimSetup, Tessellation) {
  Shape box;
  box.box = Box3{{0, 0, 0}, {2, 3, 4}};
  auto b = tessellate(box);
  CAM_ASSERT(b.ok());
  CAM_EXPECT(isStructurallyValid(b.value()));
  CAM_EXPECT_NEAR(signedVolume(b.value()), 24.0, 1e-12);

  Shape cyl;
  cyl.kind = ShapeKind::kCylinder;
  cyl.baseCenter = {1, 2, 3};
  cyl.axis = {1, 0, 0};
  cyl.radius = 5.0;
  cyl.length = 10.0;
  auto c = tessellate(cyl);
  CAM_ASSERT(c.ok());
  CAM_EXPECT(isStructurallyValid(c.value()));
  // Circumscribed prism: volume n r^2 tan(pi/n) L, outward oriented, contains the cylinder.
  const double n = kCylinderSides;
  CAM_EXPECT_NEAR(signedVolume(c.value()), n * 25.0 * std::tan(kPi / n) * 10.0, 1e-9);
  CAM_EXPECT(signedVolume(c.value()) > kPi * 25.0 * 10.0);
  const Box3 bb = bounds(c.value());
  CAM_EXPECT_NEAR(bb.min.x, 1.0, 1e-12);
  CAM_EXPECT_NEAR(bb.max.x, 11.0, 1e-12);
  CAM_EXPECT(bb.max.y >= 7.0 && bb.min.y <= -3.0 && bb.max.z >= 8.0 && bb.min.z <= -2.0);

  Shape stl;
  stl.kind = ShapeKind::kStl;
  CAM_EXPECT(!tessellate(stl).ok());
}

CAM_TEST(HsimSetup, StlBodiesAreLoadedByTheCaller) {
  auto r = parseMachineFile(kTrunnionMachine);
  if (!r.ok()) testing::reportFailure(__FILE__, __LINE__, r.error().message);
  CAM_ASSERT(r.ok());
  MachineFile f = r.value();
  CAM_ASSERT(f.bodies.size() == 3 && f.bodies[1].shape.kind == ShapeKind::kStl);
  CAM_EXPECT(f.bodies[1].shape.stlPath == "meshes/cradle.stl");
  CAM_EXPECT(f.machine.bodies[1].mesh.triangleCount() == 0);
  CAM_EXPECT(f.machine.bodies[1].placement.z == (Vec3{0, 0, 1}));
  CAM_EXPECT(f.machine.links[3].joint.min == degToRad(-120.0));
  CAM_EXPECT(f.machine.links[4].joint.continuous);
  CAM_EXPECT(f.profile.blockDelete == false && f.profile.compStartup == sim::CompStartup::kTypeB);

  Shape cube;
  cube.box = Box3{{0, 0, 0}, {1, 1, 1}};
  CAM_EXPECT(attachBodyMesh(f, "cradle", tessellate(cube).value()).ok());
  CAM_EXPECT(f.machine.bodies[1].mesh.triangleCount() == 12);
  CAM_EXPECT(attachBodyMesh(f, "platter", tessellate(cube).value()).error().code == ErrorCode::kNotFound);
  CAM_EXPECT(attachBodyMesh(f, "nothing", tessellate(cube).value()).error().code == ErrorCode::kNotFound);
  CAM_EXPECT(attachBodyMesh(f, "cradle", Mesh{}).error().code == ErrorCode::kInvalidArgument);
}
