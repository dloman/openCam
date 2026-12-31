// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
// Readers and writers for the hsim machine and job files: fixtures load, round trips, and a
// strict error for every kind of bad input, naming the field.
#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

#include "engine/sim/setup/hsim_setup.h"
#include "engine/sim/setup/setup_test_data.h"
#include "engine/testing/cam_test.h"
#include "engine/testing/data_file.h"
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
  "schema": "hsim.machine/3", "units": "mm", "id": "trunnion", "name": "test trunnion",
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
    "dwell_p_without_decimal": "seconds", "skip_same_tool_change": "unset",
    "g76_g77_shift": "y_plus", "coordinate_system": "yasnac", "g154_selects_work_offset": false,
    "optional_stop": "off", "g28_cancels_length_offset": "unset", "tool_change_xy": "tool_change_position",
    "circular_pocket_path": "unset"},
  "timing": {"axis_acceleration": [3000, 3000, 2000], "tool_change_seconds": 2.5, "spindle_start_seconds": 1.25,
             "spindle_stop_seconds": 1},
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
  CAM_ASSERT(a.toolChanger.has_value() == b.toolChanger.has_value());
  if (a.toolChanger) {
    CAM_EXPECT(a.toolChanger->pockets == b.toolChanger->pockets);
    CAM_EXPECT(a.toolChanger->centerIn.x == b.toolChanger->centerIn.x && a.toolChanger->centerIn.y == b.toolChanger->centerIn.y);
    CAM_EXPECT(a.toolChanger->centerParked.x == b.toolChanger->centerParked.x &&
               a.toolChanger->centerParked.y == b.toolChanger->centerParked.y);
    CAM_EXPECT(a.toolChanger->diameter == b.toolChanger->diameter);
    CAM_EXPECT(a.toolChanger->undersideZ == b.toolChanger->undersideZ);
  }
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
             p.blockDeleteEither == q.blockDeleteEither &&
             p.maxSubprogramNesting == q.maxSubprogramNesting && p.compMaxNonPlaneBlocks == q.compMaxNonPlaneBlocks &&
             p.dwellPWithoutDecimal == q.dwellPWithoutDecimal && p.skipSameToolChange == q.skipSameToolChange);
  CAM_EXPECT(p.g76G77Shift == q.g76G77Shift && p.coordinateSystem == q.coordinateSystem &&
             p.g154SelectsWorkOffset == q.g154SelectsWorkOffset && p.optionalStop == q.optionalStop);
  CAM_EXPECT(a.timing.axisAcceleration == b.timing.axisAcceleration &&
             a.timing.toolChangeSeconds == b.timing.toolChangeSeconds &&
             a.timing.spindleStartSeconds == b.timing.spindleStartSeconds &&
             a.timing.spindleStopSeconds == b.timing.spindleStopSeconds);
  CAM_EXPECT(a.shopRules.hMustMatchT == b.shopRules.hMustMatchT && a.shopRules.dMustMatchT == b.shopRules.dMustMatchT &&
             a.shopRules.positioningFeed == b.shopRules.positioningFeed);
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
  CAM_EXPECT(a.g52AtStart.has_value() == b.g52AtStart.has_value());
  if (a.g52AtStart && b.g52AtStart) CAM_EXPECT(*a.g52AtStart == *b.g52AtStart);
  CAM_ASSERT(a.boringBars.size() == b.boringBars.size());
  for (std::size_t i = 0; i < a.boringBars.size(); ++i) {
    const BoringBarSpec &x = a.boringBars[i], &y = b.boringBars[i];
    CAM_EXPECT(x.tool == y.tool && x.barDiameter == y.barDiameter && x.insertReach == y.insertReach &&
               x.insertWidth == y.insertWidth && x.insertHeight == y.insertHeight);
    CAM_EXPECT(x.insertDirection.has_value() == y.insertDirection.has_value());
    if (x.insertDirection && y.insertDirection) CAM_EXPECT_NEAR(*x.insertDirection, *y.insertDirection, 1e-12);
  }
}

// The writer writes version 4: a version 3 file comes back as its version 4 form (toVersion4).
void machineRoundTrip(const std::string& text) {
  auto first = parseMachineFile(text);
  CAM_ASSERT(first.ok());
  const std::string written = writeMachineFile(first.value());
  auto second = parseMachineFile(written);
  if (!second.ok()) testing::reportFailure(__FILE__, __LINE__, second.error().message + "\n" + written);
  CAM_ASSERT(second.ok());
  CAM_EXPECT(second.value().version == 4);
  auto converted = toVersion4(first.value(), kHaasClassicProfileFile);
  CAM_ASSERT(converted.ok());
  const MachineFile& expected = converted.value();
  expectSameMachine(expected, second.value());
  CAM_EXPECT(expected.controllerSettings == second.value().controllerSettings);
  CAM_EXPECT(expected.controllerProfileRef.path == second.value().controllerProfileRef.path &&
             expected.controllerProfileRef.id == second.value().controllerProfileRef.id);
  CAM_EXPECT(expected.rotary.size() == second.value().rotary.size() && expected.rapidPath == second.value().rapidPath);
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
  CAM_EXPECT(f.profile.dOffsetMeasure == sim::setup::DOffsetMeasure::kDiameter);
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
  CAM_EXPECT(f.profile.dOffsetMeasure == sim::setup::DOffsetMeasure::kDiameter);  // Setting 40
  CAM_EXPECT(f.profile.compStartup == sim::CompStartup::kTypeA);           // Setting 43
  CAM_EXPECT(f.profile.compStyle == CompStyle::kFanuc);                    // Setting 58
  CAM_EXPECT_NEAR(f.profile.g73Retract, 0.254, 1e-12);                     // Setting 22: 0.0100 in
  CAM_EXPECT_NEAR(f.profile.g83RetractAboveR, 0.12954, 1e-12);             // Setting 52: 0.0051 in
  CAM_EXPECT(f.shopRules.hMustMatchT);                                      // Setting 15
  // The shop's post file has its high feed fixed at 300 in/min (not a post property): confirmed,
  // no longer a placeholder (2026-12-22).
  CAM_EXPECT(f.shopRules.positioningFeed == 7620.0);
  for (const auto& ph : f.placeholders) CAM_EXPECT(ph.field != "shop_rules.positioning_feed");
  // Settings not seen yet stay unset, not guessed.
  CAM_EXPECT(f.profile.dwellPWithoutDecimal == DwellPWithoutDecimal::kUnset);
  // Block delete: the machinist runs the switch either way (founder, 2026-12-22): both positions
  // are checked, and the value is no longer a placeholder.
  CAM_EXPECT(f.profile.blockDeleteEither);
  for (const auto& ph : f.placeholders) CAM_EXPECT(ph.field != "controller_profile.block_delete");
  // Every travel limit and every body dimension is marked.
  for (const char* field : {"links[1].joint.min", "links[1].joint.max", "links[2].joint.min", "links[2].joint.max",
                            "links[3].joint.min", "links[3].joint.max", "bodies[0].min", "bodies[0].max",
                            "bodies[1].radius", "bodies[1].length", "bodies[2].min", "bodies[2].max",
                            "tool_change_position"}) {
    bool found = false;
    for (const Placeholder& p : f.placeholders) found = found || p.field == field;
    if (!found) testing::reportFailure(__FILE__, __LINE__, std::string("not marked PLACEHOLDER: ") + field);
  }
  // From the ID plate and the data checklist in the cabinet (photos 2026-12-22): no longer
  // placeholders.
  CAM_EXPECT(f.machine.maxSpindleRpm == 10000.0);
  CAM_EXPECT(f.machine.toolCapacity == 20);
  for (const Placeholder& p : f.placeholders)
    CAM_EXPECT(p.field != "max_spindle_rpm" && p.field != "name" && p.field != "controller_profile.control" &&
               p.field != "tool_capacity");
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
  EXPECT_MACHINE_ERROR(REPLACE(m, "hsim.machine/3", "hsim.machine/5"), ErrorCode::kUnsupported, "machine: schema");
  // A /3 body under a /4 header: the /4 keys are missing (no file is read "mostly").
  EXPECT_MACHINE_ERROR(REPLACE(m, "hsim.machine/3", "hsim.machine/4"), ErrorCode::kParse, "controller_profile.path: missing");
  // Versions 1 and 2 (no Setting 49 key / no Setting 27, 33, G154, optional stop and timing keys)
  // are refused, not read "mostly".
  EXPECT_MACHINE_ERROR(REPLACE(m, "hsim.machine/3", "hsim.machine/1"), ErrorCode::kUnsupported, "machine: schema");
  EXPECT_MACHINE_ERROR(REPLACE(m, "hsim.machine/3", "hsim.machine/2"), ErrorCode::kUnsupported, "machine: schema");
  // Version 3 keys: required, closed sets of values.
  EXPECT_MACHINE_ERROR(REPLACE(m, R"("g76_g77_shift": "x_minus",)", ""), ErrorCode::kParse,
                       "controller_profile.g76_g77_shift: missing");
  EXPECT_MACHINE_ERROR(REPLACE(m, R"("g76_g77_shift": "x_minus")", R"("g76_g77_shift": "x-")"),
                       ErrorCode::kInvalidArgument, "g76_g77_shift: unknown value");
  EXPECT_MACHINE_ERROR(REPLACE(m, R"("coordinate_system": "haas",)", ""), ErrorCode::kParse,
                       "controller_profile.coordinate_system: missing");
  EXPECT_MACHINE_ERROR(REPLACE(m, R"("g154_selects_work_offset": true)", R"("g154_selects_work_offset": "yes")"),
                       ErrorCode::kParse, "g154_selects_work_offset: expected true, false, or \"unset\"");
  EXPECT_MACHINE_ERROR(REPLACE(m, R"(,
    "optional_stop": "on")", ""), ErrorCode::kParse, "controller_profile.optional_stop: missing");
  EXPECT_MACHINE_ERROR(REPLACE(m, R"("tool_change_seconds": 4.2)", R"("tool_change_seconds": -1)"),
                       ErrorCode::kInvalidArgument, "timing.tool_change_seconds: out of range");
  EXPECT_MACHINE_ERROR(REPLACE(m, R"("axis_acceleration": [2500, 2500, 2500])", R"("axis_acceleration": [2500, -1, 2500])"),
                       ErrorCode::kInvalidArgument, "timing.axis_acceleration");
  EXPECT_MACHINE_ERROR(REPLACE(m, R"("spindle_stop_seconds": 1.5)", R"("spindle_stop_seconds": 1.5, "x": 1)"),
                       ErrorCode::kParse, "timing.x: unknown field");
  EXPECT_MACHINE_ERROR(REPLACE(m, R"(,
    "skip_same_tool_change": "off")", ""), ErrorCode::kParse, "controller_profile.skip_same_tool_change: missing");
  EXPECT_MACHINE_ERROR(REPLACE(m, R"("skip_same_tool_change": "off")", R"("skip_same_tool_change": true)"),
                       ErrorCode::kParse, "skip_same_tool_change: expected a string");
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
                       "block_delete: expected true, false, or \"either\"");
  EXPECT_MACHINE_ERROR(REPLACE(m, R"("block_delete": true,)", R"("block_delete": "both",)"), ErrorCode::kParse,
                       "block_delete: expected true, false, or \"either\"");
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
  EXPECT_JOB_ERROR(REPLACE(j, "hsim.job/3", "hsim.setup/0-provisional"), ErrorCode::kUnsupported, "job: schema");
  // Version 1 assumed H = gauge length without saying so; version 2 has no g52_at_start: refused.
  EXPECT_JOB_ERROR(REPLACE(j, "hsim.job/3", "hsim.job/1"), ErrorCode::kUnsupported, "job: schema");
  EXPECT_JOB_ERROR(REPLACE(j, "hsim.job/3", "hsim.job/2"), ErrorCode::kUnsupported, "job: schema");
  // g52_at_start: required, [x, y, z] or "unset".
  EXPECT_JOB_ERROR(REPLACE(j, R"("g52_at_start": [0, 0, 0],)", ""), ErrorCode::kParse, "job: g52_at_start: missing");
  EXPECT_JOB_ERROR(REPLACE(j, R"("g52_at_start": [0, 0, 0])", R"("g52_at_start": "none")"), ErrorCode::kParse,
                   "job: g52_at_start: expected [x, y, z] or \"unset\"");
  EXPECT_JOB_ERROR(REPLACE(j, R"("g52_at_start": [0, 0, 0])", R"("g52_at_start": [0, 0])"), ErrorCode::kParse,
                   "job: g52_at_start: expected [x, y, z]");
  EXPECT_JOB_ERROR(REPLACE(j, R"("units": "mm",
  "description")", R"("units": "cm",
  "description")"), ErrorCode::kUnsupported, "job: units: must be \"mm\" or \"inch\"");
  // Tool length reference: required, closed set of kinds, setter_top_z only with table_setter.
  const std::string ref = R"("tool_length_reference": {"kind": "tool_length"},)";
  EXPECT_JOB_ERROR(REPLACE(j, ref, ""), ErrorCode::kParse, "job: tool_length_reference: missing (required)");
  EXPECT_JOB_ERROR(REPLACE(j, ref, R"("tool_length_reference": {"kind": "presetter"},)"), ErrorCode::kInvalidArgument,
                   "tool_length_reference.kind: unknown value \"presetter\"");
  EXPECT_JOB_ERROR(REPLACE(j, ref, R"("tool_length_reference": {"kind": "table_setter"},)"), ErrorCode::kParse,
                   "tool_length_reference.setter_top_z: missing");
  EXPECT_JOB_ERROR(REPLACE(j, ref, R"("tool_length_reference": {"kind": "tool_length", "setter_top_z": -300},)"),
                   ErrorCode::kParse, "tool_length_reference.setter_top_z: unknown field");
  EXPECT_JOB_ERROR(REPLACE(j, ref, R"("tool_length_reference": {"kind": "reference_tool", "gauge_length": 150},)"),
                   ErrorCode::kParse, "tool_length_reference.tool: missing");
  EXPECT_JOB_ERROR(REPLACE(j, ref, R"("tool_length_reference": {"kind": "reference_tool", "tool": 1},)"),
                   ErrorCode::kParse, "tool_length_reference.gauge_length: missing");
  EXPECT_JOB_ERROR(REPLACE(j, ref, R"("tool_length_reference": {"kind": "reference_tool", "tool": 1, "gauge_length": 0},)"),
                   ErrorCode::kInvalidArgument, "tool_length_reference.gauge_length");
  EXPECT_JOB_ERROR(REPLACE(j, ref, R"("tool_length_reference": {"kind": "reference_tool", "tool": 1000, "gauge_length": 150},)"),
                   ErrorCode::kInvalidArgument, "tool_length_reference.tool");
  EXPECT_JOB_ERROR(REPLACE(j, ref, R"("tool_length_reference": {"kind": "reference_tool", "tool": 1, "gauge_length": 150, "setter_top_z": -300},)"),
                   ErrorCode::kParse, "tool_length_reference.setter_top_z: unknown field");
  EXPECT_JOB_ERROR(REPLACE(j, ref, R"("tool_length_reference": {"kind": "table_setter", "setter_top_z": -300, "tool": 1},)"),
                   ErrorCode::kParse, "tool_length_reference.tool: unknown field");
  EXPECT_JOB_ERROR(REPLACE(j, R"("length_check_tolerance": 0.05,)", R"("length_check_tolerance": 0,)"),
                   ErrorCode::kInvalidArgument, "length_check_tolerance: must be > 0");
  EXPECT_JOB_ERROR(REPLACE(j, R"("length_check_tolerance": 0.05,)", ""), ErrorCode::kParse,
                   "length_check_tolerance: missing");
  // Job placeholders follow the machine file's rules.
  EXPECT_JOB_ERROR(REPLACE(j, R"("placeholders": [])", R"("placeholders": [{"field": "work_offsets.G55", "note": ""}])"),
                   ErrorCode::kInvalidArgument, "job: placeholders[0].field: \"work_offsets.G55\" is not a field");
  EXPECT_JOB_ERROR(REPLACE(j, R"("placeholders": [])",
                           R"("placeholders": [{"field": "stock", "note": ""}, {"field": "stock", "note": ""}])"),
                   ErrorCode::kInvalidArgument, "duplicate placeholder");
  EXPECT_JOB_ERROR(REPLACE(j, R"("placeholders": [])", R"("placeholders": [{"field": "placeholders", "note": ""}])"),
                   ErrorCode::kInvalidArgument, "is not a field");
  // The tool library's units must be the job's.
  EXPECT_JOB_ERROR(REPLACE(j, R"("units": "mm",
    "tools")", R"("units": "inch",
    "tools")"), ErrorCode::kInvalidArgument, "tool_library.units: must be \"mm\" like the job's units");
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

// --- tool length reference, inch job files, job placeholders ----------------------------------------

namespace {

// The same job typed twice: in inch, as read off the control's screens, and in mm (every length
// x 25.4). Bull nose, tip angle, wear, two work offsets, a cylinder fixture, a table setter.
const char* kInchJob = R"({
  "schema": "hsim.job/3", "units": "inch", "machine_id": "shop-haas-vmc",
  "work_offsets": {"G55": [-10.5, -6.25, 2.5], "G54": [-15.0, -8.0, 3.0]},
  "length_offsets": {"1": {"geometry": -17.0, "wear": -0.001}, "2": {"geometry": -16.5, "wear": 0.0}},
  "diameter_offsets": {"1": {"geometry": 0.5, "wear": 0.0}, "2": {"geometry": 0.375, "wear": -0.001}},
  "tool_library": {"schema": "cam.tools/1", "units": "inch", "tools": [
    {"id": "t1", "number": 1, "description": "1/2 bull",
     "cutter": {"shape": "bull", "diameter": 0.5, "corner_radius": 0.03, "flute_length": 1.25,
                "shoulder_length": 1.4, "shank_diameter": 0.5, "overall_length": 3.0, "flutes": 3},
     "holder": {"name": "ER32", "profile": [[0.875, 0.0], [1.25, 0.6], [1.25, 1.4], [0.8, 2.5]]},
     "stick_out": 1.5, "gauge_length": 4.0},
    {"id": "t2", "number": 2, "description": "3/8 drill",
     "cutter": {"shape": "drill", "diameter": 0.375, "tip_angle_deg": 118.0, "flute_length": 2.0,
                "shank_diameter": 0.375, "overall_length": 4.0},
     "holder": {"name": "ER32", "profile": [[0.875, 0.0], [1.25, 0.6], [1.25, 1.4], [0.8, 2.5]]},
     "stick_out": 2.0, "gauge_length": 4.5}]},
  "setup_wcs": "G54",
  "stock": {"min": [0.0, 0.0, -1.0], "max": [4.0, 2.0, 0.0]},
  "fixtures": [
    {"name": "jaw", "kind": "vise_jaw", "do_not_cut": true, "shape": "box", "min": [-1.0, -0.75, -3.0], "max": [5.0, 0.0, -0.2]},
    {"name": "pin", "kind": "plate", "do_not_cut": true, "shape": "cylinder", "base_center": [-0.5, 1.0, -1.0],
     "axis": [0, 0, 1], "radius": 0.125, "length": 0.75}],
  "subprograms": [],
  "tool_length_reference": {"kind": "table_setter", "setter_top_z": -21.0},
  "length_check_tolerance": 0.002,
  "g52_at_start": [0.5, -0.25, 0],
  "placeholders": [{"field": "tool_length_reference.setter_top_z", "note": "not measured"}]
})";

const char* kMmTwinJob = R"({
  "schema": "hsim.job/3", "units": "mm", "machine_id": "shop-haas-vmc",
  "work_offsets": {"G55": [-266.7, -158.75, 63.5], "G54": [-381.0, -203.2, 76.2]},
  "length_offsets": {"1": {"geometry": -431.8, "wear": -0.0254}, "2": {"geometry": -419.1, "wear": 0.0}},
  "diameter_offsets": {"1": {"geometry": 12.7, "wear": 0.0}, "2": {"geometry": 9.525, "wear": -0.0254}},
  "tool_library": {"schema": "cam.tools/1", "units": "mm", "tools": [
    {"id": "t1", "number": 1, "description": "1/2 bull",
     "cutter": {"shape": "bull", "diameter": 12.7, "corner_radius": 0.762, "flute_length": 31.75,
                "shoulder_length": 35.56, "shank_diameter": 12.7, "overall_length": 76.2, "flutes": 3},
     "holder": {"name": "ER32", "profile": [[22.225, 0.0], [31.75, 15.24], [31.75, 35.56], [20.32, 63.5]]},
     "stick_out": 38.1, "gauge_length": 101.6},
    {"id": "t2", "number": 2, "description": "3/8 drill",
     "cutter": {"shape": "drill", "diameter": 9.525, "tip_angle_deg": 118.0, "flute_length": 50.8,
                "shank_diameter": 9.525, "overall_length": 101.6},
     "holder": {"name": "ER32", "profile": [[22.225, 0.0], [31.75, 15.24], [31.75, 35.56], [20.32, 63.5]]},
     "stick_out": 50.8, "gauge_length": 114.3}]},
  "setup_wcs": "G54",
  "stock": {"min": [0.0, 0.0, -25.4], "max": [101.6, 50.8, 0.0]},
  "fixtures": [
    {"name": "jaw", "kind": "vise_jaw", "do_not_cut": true, "shape": "box", "min": [-25.4, -19.05, -76.2], "max": [127.0, 0.0, -5.08]},
    {"name": "pin", "kind": "plate", "do_not_cut": true, "shape": "cylinder", "base_center": [-12.7, 25.4, -25.4],
     "axis": [0, 0, 1], "radius": 3.175, "length": 19.05}],
  "subprograms": [],
  "tool_length_reference": {"kind": "table_setter", "setter_top_z": -533.4},
  "length_check_tolerance": 0.0508,
  "g52_at_start": [12.7, -6.35, 0],
  "placeholders": [{"field": "tool_length_reference.setter_top_z", "note": "not measured"}]
})";

bool near9(double a, double b) { return std::abs(a - b) <= 1e-9; }
bool near9(const Vec3& a, const Vec3& b) { return near9(a.x, b.x) && near9(a.y, b.y) && near9(a.z, b.z); }

// Every field of two jobs, lengths within 1e-9 mm.
void expectJobsNear(const JobFile& a, const JobFile& b, int line) {
  auto check = [line](bool ok, const char* what) {
    if (!ok) testing::reportFailure(__FILE__, line, std::string("jobs differ: ") + what);
  };
  check(a.description == b.description && a.machineId == b.machineId && a.setupWcs == b.setupWcs, "header");
  check(a.workOffsets.size() == b.workOffsets.size(), "work offset count");
  for (std::size_t i = 0; i < std::min(a.workOffsets.size(), b.workOffsets.size()); ++i)
    check(a.workOffsets[i].code == b.workOffsets[i].code && near9(a.workOffsets[i].value, b.workOffsets[i].value),
          "work offset");
  auto regs = [&](const std::map<int, OffsetRegister>& x, const std::map<int, OffsetRegister>& y, const char* what) {
    check(x.size() == y.size(), what);
    for (const auto& [n, r] : x) {
      auto it = y.find(n);
      check(it != y.end() && near9(r.geometry, it->second.geometry) && near9(r.wear, it->second.wear), what);
    }
  };
  regs(a.lengthOffsets, b.lengthOffsets, "length offsets");
  regs(a.diameterOffsets, b.diameterOffsets, "diameter offsets");
  check(a.tools.size() == b.tools.size(), "tool count");
  for (std::size_t i = 0; i < std::min(a.tools.size(), b.tools.size()); ++i) {
    const Tool &s = a.tools[i], &t = b.tools[i];
    const Cutter &c = s.assembly.cutter, &d = t.assembly.cutter;
    check(s.id == t.id && s.number == t.number && s.description == t.description &&
              s.lengthOffset == t.lengthOffset && s.diameterOffset == t.diameterOffset,
          "tool identity");
    check(c.shape == d.shape && c.flutes == d.flutes && near9(c.diameter, d.diameter) &&
              near9(c.cornerRadius, d.cornerRadius) && near9(c.tipDiameter, d.tipDiameter) &&
              near9(c.tipAngle, d.tipAngle) && near9(c.fluteLength, d.fluteLength) &&
              near9(c.shoulderLength, d.shoulderLength) && near9(c.shankDiameter, d.shankDiameter) &&
              near9(c.overallLength, d.overallLength) && near9(c.threadPitch, d.threadPitch),
          "cutter");
    check(near9(s.assembly.stickOut, t.assembly.stickOut) && near9(s.assembly.gaugeLength, t.assembly.gaugeLength),
          "stick-out / gauge length");
    check(s.assembly.holder.name == t.assembly.holder.name &&
              s.assembly.holder.profile.size() == t.assembly.holder.profile.size(),
          "holder");
    for (std::size_t k = 0; k < std::min(s.assembly.holder.profile.size(), t.assembly.holder.profile.size()); ++k)
      check(near9(s.assembly.holder.profile[k].x, t.assembly.holder.profile[k].x) &&
                near9(s.assembly.holder.profile[k].y, t.assembly.holder.profile[k].y),
            "holder profile");
    check(s.cuttingData.size() == t.cuttingData.size(), "cutting data");
  }
  check(near9(a.stock.min, b.stock.min) && near9(a.stock.max, b.stock.max), "stock");
  check(a.g52AtStart.has_value() == b.g52AtStart.has_value() &&
            (!a.g52AtStart || near9(*a.g52AtStart, *b.g52AtStart)),
        "g52_at_start");
  check(a.fixtures.size() == b.fixtures.size(), "fixture count");
  for (std::size_t i = 0; i < std::min(a.fixtures.size(), b.fixtures.size()); ++i) {
    const Shape &s = a.fixtures[i].shape, &t = b.fixtures[i].shape;
    check(a.fixtures[i].name == b.fixtures[i].name && a.fixtures[i].kind == b.fixtures[i].kind && s.kind == t.kind,
          "fixture");
    if (s.kind == ShapeKind::kBox && t.kind == ShapeKind::kBox)
      check(near9(s.box.min, t.box.min) && near9(s.box.max, t.box.max), "fixture box");
    if (s.kind == ShapeKind::kCylinder && t.kind == ShapeKind::kCylinder)
      check(near9(s.baseCenter, t.baseCenter) && near9(s.axis, t.axis) && near9(s.radius, t.radius) &&
                near9(s.length, t.length),
            "fixture cylinder");
  }
  check(a.subprograms.size() == b.subprograms.size(), "subprograms");
  check(a.toolLengthReference.kind == b.toolLengthReference.kind &&
            near9(a.toolLengthReference.setterTopZ, b.toolLengthReference.setterTopZ),
        "tool length reference");
  check(near9(a.lengthCheckTolerance, b.lengthCheckTolerance), "length check tolerance");
  check(a.placeholders.size() == b.placeholders.size(), "placeholder count");
  for (std::size_t i = 0; i < std::min(a.placeholders.size(), b.placeholders.size()); ++i)
    check(a.placeholders[i].field == b.placeholders[i].field && a.placeholders[i].note == b.placeholders[i].note,
          "placeholder");
}

}  // namespace

CAM_TEST(HsimSetup, ToolLengthReferenceLoads) {
  auto basic = parseJobFile(jobText("vise_basic"));
  CAM_ASSERT(basic.ok());
  CAM_EXPECT(basic.value().toolLengthReference.kind == ToolLengthReferenceKind::kToolLength);
  CAM_EXPECT(basic.value().toolLengthReference.offset() == 0.0);
  CAM_EXPECT(basic.value().lengthCheckTolerance == 0.05);
  CAM_EXPECT(basic.value().placeholders.empty());
  auto setter = parseJobFile(REPLACE(jobText("vise_basic"), R"("tool_length_reference": {"kind": "tool_length"})",
                                     R"("tool_length_reference": {"kind": "table_setter", "setter_top_z": -305.5})"));
  if (!setter.ok()) testing::reportFailure(__FILE__, __LINE__, setter.error().message);
  CAM_ASSERT(setter.ok());
  CAM_EXPECT(setter.value().toolLengthReference.kind == ToolLengthReferenceKind::kTableSetter);
  CAM_EXPECT(setter.value().toolLengthReference.offset() == -305.5);
  jobRoundTrip(REPLACE(jobText("vise_basic"), R"("tool_length_reference": {"kind": "tool_length"})",
                       R"("tool_length_reference": {"kind": "table_setter", "setter_top_z": -305.5})"));
}

// The shop's scheme: T1 (Haimer at zero-zero) is the reference tool with H = 0; S = -Lref.
CAM_TEST(HsimSetup, ReferenceToolLoads) {
  const char* kRef = R"("tool_length_reference": {"kind": "reference_tool", "tool": 1, "gauge_length": 152.5})";
  auto job = parseJobFile(REPLACE(jobText("vise_basic"), R"("tool_length_reference": {"kind": "tool_length"})", kRef));
  if (!job.ok()) testing::reportFailure(__FILE__, __LINE__, job.error().message);
  CAM_ASSERT(job.ok());
  const ToolLengthReference& r = job.value().toolLengthReference;
  CAM_EXPECT(r.kind == ToolLengthReferenceKind::kReferenceTool);
  CAM_EXPECT(r.referenceTool == 1);
  CAM_EXPECT(r.referenceGaugeLength == 152.5);
  CAM_EXPECT(r.offset() == -152.5);
  jobRoundTrip(REPLACE(jobText("vise_basic"), R"("tool_length_reference": {"kind": "tool_length"})", kRef));
}

CAM_TEST(HsimSetup, InchJobLoadsToItsMmTwin) {
  auto inch = parseJobFile(kInchJob);
  if (!inch.ok()) testing::reportFailure(__FILE__, __LINE__, inch.error().message);
  auto mm = parseJobFile(kMmTwinJob);
  if (!mm.ok()) testing::reportFailure(__FILE__, __LINE__, mm.error().message);
  CAM_ASSERT(inch.ok() && mm.ok());
  expectJobsNear(inch.value(), mm.value(), __LINE__);
  // Spot values: converted once, angles and unit vectors untouched.
  CAM_EXPECT_NEAR(inch.value().workOffsets[0].value.x, -381.0, 1e-9);
  CAM_EXPECT_NEAR(inch.value().tools[1].assembly.cutter.tipAngle, degToRad(118.0), 1e-12);
  CAM_EXPECT(inch.value().fixtures[1].shape.axis == (Vec3{0, 0, 1}));
  CAM_EXPECT_NEAR(inch.value().toolLengthReference.setterTopZ, -533.4, 1e-9);
  CAM_EXPECT_NEAR(inch.value().lengthCheckTolerance, 0.0508, 1e-12);
  // The writer writes mm; reading that back gives the same job.
  const std::string written = writeJobFile(inch.value());
  CAM_EXPECT(written.find("\"units\": \"inch\"") == std::string::npos);
  auto again = parseJobFile(written);
  if (!again.ok()) testing::reportFailure(__FILE__, __LINE__, again.error().message + "\n" + written);
  CAM_ASSERT(again.ok());
  expectJobsNear(inch.value(), again.value(), __LINE__);
}

CAM_TEST(HsimSetupErrors, InchJobFile) {
  const std::string j = kInchJob;
  // Bounds apply after conversion: 4000 in = 101 600 mm is beyond the 100 000 mm bound.
  EXPECT_JOB_ERROR(REPLACE(j, R"("G55": [-10.5,)", R"("G55": [-4000,)"), ErrorCode::kInvalidArgument,
                   "work_offsets.G55[0]: out of range: -101600 not in [-1e+05, 1e+05] (mm, after converting from inch)");
  // An mm tool library inside an inch job is refused, never mixed.
  EXPECT_JOB_ERROR(REPLACE(j, R"("schema": "cam.tools/1", "units": "inch")", R"("schema": "cam.tools/1", "units": "mm")"),
                   ErrorCode::kInvalidArgument, "tool_library.units: must be \"inch\" like the job's units");
  // Cutting data has no defined inch meaning: refused.
  EXPECT_JOB_ERROR(REPLACE(j, R"("stick_out": 2.0, "gauge_length": 4.5})",
                           R"("stick_out": 2.0, "gauge_length": 4.5, "cutting": [{"material": "steel", "vc": 100, "fz": 0.002}]})"),
                   ErrorCode::kUnsupported, "\"cutting\" data is not accepted in an inch job file");
}

CAM_TEST(HsimSetup, ShopTemplateLoads) {
  auto r = parseJobFile(jobText("shop_template"));
  if (!r.ok()) testing::reportFailure(__FILE__, __LINE__, r.error().message);
  CAM_ASSERT(r.ok());
  const JobFile& j = r.value();
  CAM_EXPECT(j.machineId == "shop-haas-vmc");
  // The shop's scheme: T1 is the Haimer (reference tool, H1 = 0), H = L - Lref for the others.
  CAM_EXPECT(j.toolLengthReference.kind == ToolLengthReferenceKind::kReferenceTool);
  CAM_EXPECT(j.toolLengthReference.referenceTool == 1);
  CAM_EXPECT_NEAR(j.toolLengthReference.referenceGaugeLength, 6.0 * 25.4, 1e-9);
  CAM_EXPECT_NEAR(j.workOffsets[0].value.z, -12.0 * 25.4, 1e-9);
  CAM_EXPECT(j.lengthOffsets.at(1).total() == 0.0);
  CAM_EXPECT_NEAR(j.lengthOffsets.at(2).total(), -2.0 * 25.4, 1e-9);
  CAM_EXPECT_NEAR(j.tools[0].assembly.gaugeLength, 4.0 * 25.4, 1e-9);
  CAM_EXPECT(j.tools[0].number == 2);
  // Every value to be copied off the control is marked.
  for (const char* field : {"tool_length_reference.gauge_length", "work_offsets.G54", "length_offsets.1",
                            "length_offsets.2", "length_offsets.3", "diameter_offsets.2", "diameter_offsets.3",
                            "tool_library.tools[0]",
                            "tool_library.tools[1]", "length_offsets.4", "tool_library.tools[2]", "boring_bars[0]",
                            "stock", "fixtures"}) {
    bool found = false;
    for (const Placeholder& p : j.placeholders) found = found || p.field == field;
    if (!found) testing::reportFailure(__FILE__, __LINE__, std::string("template value not marked PLACEHOLDER: ") + field);
  }
  for (const Tool& t : j.tools) CAM_EXPECT(t.description.find("PLACEHOLDER") != std::string::npos);
  // T4 is a boring bar (placeholder sizes), its oriented insert direction not known yet.
  CAM_ASSERT(j.boringBars.size() == 1);
  const BoringBarSpec& bar = j.boringBars[0];
  CAM_EXPECT(bar.tool == 4 && !bar.insertDirection.has_value());
  CAM_EXPECT_NEAR(bar.barDiameter, 0.5 * 25.4, 1e-9);
  CAM_EXPECT_NEAR(bar.insertReach, 0.375 * 25.4, 1e-9);
  const Tool* t4 = findTool(j, 4);
  CAM_ASSERT(t4 != nullptr);
  CAM_EXPECT_NEAR(t4->assembly.cutter.diameter, 2.0 * bar.insertReach, 1e-9);
  CAM_EXPECT_NEAR(j.lengthOffsets.at(4).total() + j.toolLengthReference.referenceGaugeLength, t4->assembly.gaugeLength, 1e-9);
  // Written in mm, it reads back the same.
  auto again = parseJobFile(writeJobFile(j));
  CAM_ASSERT(again.ok());
  expectJobsNear(j, again.value(), __LINE__);
}

CAM_TEST(HsimSetup, SkipSameToolChangeSetting) {
  auto shop = parseMachineFile(shopMachineText());
  CAM_ASSERT(shop.ok());
  CAM_EXPECT(shop.value().profile.skipSameToolChange == OnOffSetting::kOn);  // Setting 49: ON
  auto test = parseMachineFile(testMachineText());
  CAM_ASSERT(test.ok());
  CAM_EXPECT(test.value().profile.skipSameToolChange == OnOffSetting::kOff);
  auto unset = parseMachineFile(REPLACE(testMachineText(), R"("skip_same_tool_change": "off")",
                                        R"("skip_same_tool_change": "unset")"));
  CAM_ASSERT(unset.ok());
  CAM_EXPECT(unset.value().profile.skipSameToolChange == OnOffSetting::kUnset);
  CAM_EXPECT(ControllerProfile{}.skipSameToolChange == OnOffSetting::kUnset);  // fail-closed default
  machineRoundTrip(REPLACE(testMachineText(), R"("skip_same_tool_change": "off")", R"("skip_same_tool_change": "on")"));
}

// Version 3 controller profile keys and machine timing.
CAM_TEST(HsimSetup, Version3ProfileAndTiming) {
  auto test = parseMachineFile(testMachineText());
  CAM_ASSERT(test.ok());
  const ControllerProfile& p = test.value().profile;
  CAM_EXPECT(p.g76G77Shift == sim::setup::BoringShift::kXMinus);
  CAM_EXPECT(p.coordinateSystem == sim::setup::CoordinateSystemStyle::kHaas);
  CAM_EXPECT(p.g154SelectsWorkOffset == YesNoSetting::kYes);
  CAM_EXPECT(p.optionalStop == OnOffSetting::kOn);
  CAM_EXPECT(test.value().timing.axisAcceleration == (Vec3{2500, 2500, 2500}));
  CAM_EXPECT(test.value().timing.toolChangeSeconds == 4.2);
  CAM_EXPECT(test.value().timing.spindleStartSeconds == 2.0);
  CAM_EXPECT(test.value().timing.spindleStopSeconds == 1.5);
  // Shop: Setting 27 X-, Setting 33 HAAS, the rest unset (docs/hsim/shop-haas-settings.md).
  auto shop = parseMachineFile(shopMachineText());
  CAM_ASSERT(shop.ok());
  CAM_EXPECT(shop.value().profile.g76G77Shift == sim::setup::BoringShift::kXMinus);
  CAM_EXPECT(shop.value().profile.coordinateSystem == sim::setup::CoordinateSystemStyle::kHaas);
  CAM_EXPECT(shop.value().profile.g154SelectsWorkOffset == YesNoSetting::kUnset);
  CAM_EXPECT(shop.value().profile.optionalStop == OnOffSetting::kUnset);
  // Fail-closed in-memory defaults.
  const ControllerProfile d;
  CAM_EXPECT(d.g76G77Shift == sim::setup::BoringShift::kUnset && d.coordinateSystem == sim::setup::CoordinateSystemStyle::kUnset &&
             d.g154SelectsWorkOffset == YesNoSetting::kUnset && d.optionalStop == OnOffSetting::kUnset);
  // Round trips, every value of every new key.
  const std::string m = testMachineText();
  for (const char* v : {"\"unset\"", "false"})
    machineRoundTrip(REPLACE(m, R"("g154_selects_work_offset": true)", std::string("\"g154_selects_work_offset\": ") + v));
  for (const char* v : {"unset", "x_plus", "y_plus", "y_minus"})
    machineRoundTrip(REPLACE(m, R"("g76_g77_shift": "x_minus")", std::string("\"g76_g77_shift\": \"") + v + "\""));
  for (const char* v : {"unset", "fanuc", "yasnac"})
    machineRoundTrip(REPLACE(m, R"("coordinate_system": "haas")", std::string("\"coordinate_system\": \"") + v + "\""));
  for (const char* v : {"unset", "off"})
    machineRoundTrip(REPLACE(m, R"("optional_stop": "on")", std::string("\"optional_stop\": \"") + v + "\""));
}

// Later version 3 keys: g28_cancels_length_offset, tool_change_xy, circular_pocket_path. Required,
// strict, fail-closed in memory; the shop file has them "unset" (and listed as placeholders).
CAM_TEST(HsimSetup, G28ToolChangeAndPocketPathKeys) {
  auto test = parseMachineFile(testMachineText());
  CAM_ASSERT(test.ok());
  CAM_EXPECT(test.value().profile.g28CancelsLengthOffset == YesNoSetting::kYes);
  CAM_EXPECT(test.value().profile.toolChangeXY == ToolChangeXYSetting::kStay);
  CAM_EXPECT(test.value().profile.circularPocketPath == sim::setup::CircularPocketPath::kAssumedSemicircleLeadIn);
  auto shop = parseMachineFile(testdata::shopMachineText());
  CAM_ASSERT(shop.ok());
  CAM_EXPECT(shop.value().profile.g28CancelsLengthOffset == YesNoSetting::kUnset);
  // Answered by the machinist (2026-12-22): X and Y stay put at M06.
  CAM_EXPECT(shop.value().profile.toolChangeXY == ToolChangeXYSetting::kStay);
  CAM_EXPECT(shop.value().profile.circularPocketPath == sim::setup::CircularPocketPath::kUnset);
  int listed = 0;
  for (const auto& p : shop.value().placeholders)
    listed += p.field == "controller_profile.g28_cancels_length_offset" || p.field == "controller_profile.tool_change_xy" ||
              p.field == "controller_profile.circular_pocket_path";
  CAM_EXPECT(listed == 2);
  const ControllerProfile d;
  CAM_EXPECT(d.g28CancelsLengthOffset == YesNoSetting::kUnset && d.toolChangeXY == ToolChangeXYSetting::kUnset &&
             d.circularPocketPath == sim::setup::CircularPocketPath::kUnset);
  const std::string m = testMachineText();
  EXPECT_MACHINE_ERROR(REPLACE(m, R"("g28_cancels_length_offset": true,)", ""), ErrorCode::kParse,
                       "controller_profile.g28_cancels_length_offset: missing");
  EXPECT_MACHINE_ERROR(REPLACE(m, R"("g28_cancels_length_offset": true)", R"("g28_cancels_length_offset": "yes")"),
                       ErrorCode::kParse, "g28_cancels_length_offset: expected true, false, or \"unset\"");
  EXPECT_MACHINE_ERROR(REPLACE(m, R"("tool_change_xy": "stay",)", ""), ErrorCode::kParse,
                       "controller_profile.tool_change_xy: missing");
  EXPECT_MACHINE_ERROR(REPLACE(m, R"("tool_change_xy": "stay")", R"("tool_change_xy": "home")"),
                       ErrorCode::kInvalidArgument, "tool_change_xy: unknown value");
  EXPECT_MACHINE_ERROR(REPLACE(m, R"(,
    "circular_pocket_path": "semicircle_lead_in")", ""), ErrorCode::kParse,
                       "controller_profile.circular_pocket_path: missing");
  EXPECT_MACHINE_ERROR(REPLACE(m, R"("circular_pocket_path": "semicircle_lead_in")", R"("circular_pocket_path": "spiral")"),
                       ErrorCode::kInvalidArgument, "circular_pocket_path: unknown value");
  for (const char* v : {"\"unset\"", "false"})
    machineRoundTrip(REPLACE(m, R"("g28_cancels_length_offset": true)", std::string("\"g28_cancels_length_offset\": ") + v));
  for (const char* v : {"unset", "tool_change_position"})
    machineRoundTrip(REPLACE(m, R"("tool_change_xy": "stay")", std::string("\"tool_change_xy\": \"") + v + "\""));
  machineRoundTrip(REPLACE(m, R"("circular_pocket_path": "semicircle_lead_in")", R"("circular_pocket_path": "unset")"));
}

CAM_TEST(HsimSetup, G52AtStart) {
  auto basic = parseJobFile(jobText("vise_basic"));
  CAM_ASSERT(basic.ok());
  CAM_ASSERT(basic.value().g52AtStart.has_value());
  CAM_EXPECT(*basic.value().g52AtStart == (Vec3{0, 0, 0}));
  auto shop = parseJobFile(jobText("shop_template"));
  CAM_ASSERT(shop.ok());
  CAM_EXPECT(!shop.value().g52AtStart.has_value());   // "unset", and a placeholder
  CAM_EXPECT(!JobFile{}.g52AtStart.has_value());       // fail-closed default
  // Inch files convert it like every length.
  auto inch = parseJobFile(REPLACE(jobText("shop_template"), R"("g52_at_start": "unset")", R"("g52_at_start": [1, -0.5, 0.25])"));
  CAM_ASSERT(inch.ok());
  CAM_EXPECT(*inch.value().g52AtStart == (Vec3{25.4, -12.7, 6.35}));
  // Written and read back, both forms.
  for (const JobFile& j : {basic.value(), shop.value(), inch.value()}) {
    auto again = parseJobFile(writeJobFile(j));
    CAM_ASSERT(again.ok());
    CAM_EXPECT(again.value().g52AtStart.has_value() == j.g52AtStart.has_value());
    if (j.g52AtStart) CAM_EXPECT(*again.value().g52AtStart == *j.g52AtStart);
  }
}

// --- boring bars (optional job key "boring_bars") ---------------------------------------------

namespace {
// vise_basic (T1: 10 mm flat, flutes 22) with T1 declared a boring bar; `entry` replaces the
// boring_bars array.
std::string boringJob(const std::string& entry) {
  return REPLACE(jobText("vise_basic"), R"("placeholders": [])", R"("boring_bars": )" + entry + R"(,
  "placeholders": [])");
}
const char* kBar = R"([{"tool": 1, "bar_diameter": 6, "insert_reach": 5, "insert_width": 3, "insert_height": 3, "insert_direction_deg": 90}])";
}  // namespace

CAM_TEST(HsimSetup, BoringBarsLoad) {
  // Absent: none, and the writer leaves the key out (version 3 files read and write as before).
  auto basic = parseJobFile(jobText("vise_basic"));
  CAM_ASSERT(basic.ok());
  CAM_EXPECT(basic.value().boringBars.empty());
  CAM_EXPECT(writeJobFile(basic.value()).find("boring_bars") == std::string::npos);
  CAM_EXPECT(findBoringBar(basic.value(), 1) == nullptr);

  auto j = parseJobFile(boringJob(kBar));
  CAM_ASSERT(j.ok());
  CAM_ASSERT(j.value().boringBars.size() == 1);
  const BoringBarSpec& b = j.value().boringBars[0];
  CAM_EXPECT(b.tool == 1 && b.barDiameter == 6.0 && b.insertReach == 5.0 && b.insertWidth == 3.0 && b.insertHeight == 3.0);
  CAM_ASSERT(b.insertDirection.has_value());
  CAM_EXPECT_NEAR(*b.insertDirection, kPi / 2, 1e-15);
  CAM_EXPECT(findBoringBar(j.value(), 1) == &j.value().boringBars[0]);
  CAM_EXPECT(findBoringBar(j.value(), 2) == nullptr);
  jobRoundTrip(boringJob(kBar));

  // "unset" direction: read, written back as "unset".
  const std::string unset = REPLACE(std::string(kBar), R"("insert_direction_deg": 90)", R"("insert_direction_deg": "unset")");
  auto u = parseJobFile(boringJob(unset));
  CAM_ASSERT(u.ok());
  CAM_EXPECT(!u.value().boringBars[0].insertDirection.has_value());
  CAM_EXPECT(writeJobFile(u.value()).find(R"("insert_direction_deg": "unset")") != std::string::npos);
  jobRoundTrip(boringJob(unset));
  // A placeholder may name the field (then every run is "cannot verify", like any placeholder).
  auto ph = parseJobFile(REPLACE(boringJob(kBar), R"("placeholders": [])",
                                 R"("placeholders": [{"field": "boring_bars[0].insert_direction_deg", "note": "not read off the machine"}])"));
  CAM_EXPECT(ph.ok());

  // Two bars, written sorted by tool.
  const std::string two = R"([{"tool": 3, "bar_diameter": 5, "insert_reach": 3.4, "insert_width": 2, "insert_height": 2, "insert_direction_deg": -45},
    {"tool": 1, "bar_diameter": 6, "insert_reach": 5, "insert_width": 3, "insert_height": 3, "insert_direction_deg": 0}])";
  auto t = parseJobFile(boringJob(two));
  CAM_ASSERT(t.ok());
  CAM_ASSERT(t.value().boringBars.size() == 2);
  CAM_EXPECT(t.value().boringBars[0].tool == 1 && t.value().boringBars[1].tool == 3);
  jobRoundTrip(boringJob(two));
}

CAM_TEST(HsimSetup, BoringBarsInInch) {
  // Inch job: the four lengths x 25.4 at load, the direction unchanged. The template's T4
  // placeholder entry is replaced by one for T2 with a direction.
  auto j = parseJobFile(REPLACE(jobText("shop_template"),
                                R"({"tool": 4, "bar_diameter": 0.5, "insert_reach": 0.375, "insert_width": 0.15, "insert_height": 0.15, "insert_direction_deg": "unset"})",
                                R"({"tool": 2, "bar_diameter": 0.3, "insert_reach": 0.25, "insert_width": 0.05, "insert_height": 0.06, "insert_direction_deg": 180})"));
  if (!j.ok()) testing::reportFailure(__FILE__, __LINE__, j.error().message);
  CAM_ASSERT(j.ok());
  const BoringBarSpec& b = j.value().boringBars.at(0);
  CAM_EXPECT_NEAR(b.barDiameter, 7.62, 1e-12);
  CAM_EXPECT_NEAR(b.insertReach, 6.35, 1e-12);
  CAM_EXPECT_NEAR(b.insertWidth, 1.27, 1e-12);
  CAM_EXPECT_NEAR(b.insertHeight, 1.524, 1e-12);
  CAM_EXPECT_NEAR(*b.insertDirection, kPi, 1e-15);
}

CAM_TEST(HsimSetupErrors, BoringBars) {
  const std::string bar = kBar;
  auto with = [&](const std::string& from, const std::string& to) { return boringJob(REPLACE(bar, from, to)); };
  EXPECT_JOB_ERROR(boringJob(R"({"tool": 1})"), ErrorCode::kParse, "job: boring_bars: expected an array");
  EXPECT_JOB_ERROR(boringJob("[1]"), ErrorCode::kParse, "job: boring_bars[0]: expected an object");
  EXPECT_JOB_ERROR(with(R"("tool": 1)", R"("tool": 4)"), ErrorCode::kInvalidArgument,
                   "job: boring_bars[0].tool: T4 is not in tool_library");
  EXPECT_JOB_ERROR(boringJob(REPLACE(bar, "]", ", " + bar.substr(1))), ErrorCode::kInvalidArgument,
                   "job: boring_bars[1].tool: T1 is listed twice");
  EXPECT_JOB_ERROR(with(R"("bar_diameter": 6, )", ""), ErrorCode::kParse, "job: boring_bars[0].bar_diameter: missing");
  EXPECT_JOB_ERROR(with(R"(, "insert_direction_deg": 90)", ""), ErrorCode::kParse,
                   "job: boring_bars[0].insert_direction_deg: missing");
  EXPECT_JOB_ERROR(with(R"("insert_height": 3)", R"("insert_height": 3, "insert_length": 4)"), ErrorCode::kParse,
                   "job: boring_bars[0].insert_length: unknown field");
  EXPECT_JOB_ERROR(with(R"("insert_width": 3)", R"("insert_width": 0)"), ErrorCode::kInvalidArgument,
                   "job: boring_bars[0].insert_width: must be > 0");
  EXPECT_JOB_ERROR(with(R"("insert_direction_deg": 90)", R"("insert_direction_deg": 400)"), ErrorCode::kInvalidArgument,
                   "job: boring_bars[0].insert_direction_deg: out of range");
  EXPECT_JOB_ERROR(with(R"("insert_direction_deg": 90)", R"("insert_direction_deg": "up")"), ErrorCode::kParse,
                   "job: boring_bars[0].insert_direction_deg: expected degrees or \"unset\"");
  // The revolved flutes must be the circle the insert sweeps; the bar and insert must fit it.
  EXPECT_JOB_ERROR(with(R"("insert_reach": 5)", R"("insert_reach": 6)"), ErrorCode::kInvalidArgument,
                   "job: boring_bars[0].insert_reach: T1 cutter.diameter (10 mm) must be 2 x insert_reach (12 mm)");
  EXPECT_JOB_ERROR(with(R"("bar_diameter": 6)", R"("bar_diameter": 11)"), ErrorCode::kInvalidArgument,
                   "job: boring_bars[0].bar_diameter: exceeds 2 x insert_reach");
  EXPECT_JOB_ERROR(with(R"("insert_width": 3)", R"("insert_width": 10)"), ErrorCode::kInvalidArgument,
                   "job: boring_bars[0].insert_width: must be less than 2 x insert_reach");
  EXPECT_JOB_ERROR(with(R"("insert_height": 3)", R"("insert_height": 23)"), ErrorCode::kInvalidArgument,
                   "job: boring_bars[0].insert_height: exceeds T1 cutter.flute_length");
}

// g53_ignores_length_offset: optional when reading (absent = unset), true / false / "unset";
// always written.
CAM_TEST(HsimSetup, G53IgnoresLengthOffsetKey) {
  const std::string m = testMachineText();
  auto absent = parseMachineFile(m);
  CAM_ASSERT(absent.ok());
  CAM_EXPECT(absent.value().profile.g53IgnoresLengthOffset == YesNoSetting::kUnset);
  CAM_EXPECT(writeMachineFile(absent.value()).find(R"("g53_ignores_length_offset": "unset")") != std::string::npos);
  machineRoundTrip(m);
  auto shop = parseMachineFile(testdata::shopMachineText());
  CAM_ASSERT(shop.ok());
  CAM_EXPECT(shop.value().profile.g53IgnoresLengthOffset == YesNoSetting::kUnset);
  const std::string anchor = R"("circular_pocket_path": "semicircle_lead_in")";
  auto with = [&](const std::string& v) {
    return REPLACE(m, anchor, std::string(anchor) + ",\n    \"g53_ignores_length_offset\": " + v);
  };
  auto yes = parseMachineFile(with("true"));
  CAM_ASSERT(yes.ok());
  CAM_EXPECT(yes.value().profile.g53IgnoresLengthOffset == YesNoSetting::kYes);
  auto no = parseMachineFile(with("false"));
  CAM_ASSERT(no.ok());
  CAM_EXPECT(no.value().profile.g53IgnoresLengthOffset == YesNoSetting::kNo);
  auto unset = parseMachineFile(with("\"unset\""));
  CAM_ASSERT(unset.ok());
  CAM_EXPECT(unset.value().profile.g53IgnoresLengthOffset == YesNoSetting::kUnset);
  EXPECT_MACHINE_ERROR(with("\"yes\""), ErrorCode::kParse,
                       "g53_ignores_length_offset: expected true, false, or \"unset\"");
  machineRoundTrip(with("true"));
  machineRoundTrip(with("false"));
}

// g72_first_hole (inventory gap 5): optional when reading (absent = unset), "unset" /
// "at_start_point" / "one_spacing_from_start"; always written.
CAM_TEST(HsimSetup, G72FirstHoleKey) {
  const std::string m = testMachineText();
  auto absent = parseMachineFile(m);
  CAM_ASSERT(absent.ok());
  CAM_EXPECT(absent.value().profile.g72FirstHole == sim::setup::BoltLineFirstHole::kUnset);
  CAM_EXPECT(writeMachineFile(absent.value()).find(R"("g72_first_hole": "unset")") != std::string::npos);
  auto shop = parseMachineFile(testdata::shopMachineText());
  CAM_ASSERT(shop.ok());
  CAM_EXPECT(shop.value().profile.g72FirstHole == sim::setup::BoltLineFirstHole::kUnset);
  const std::string anchor = R"("circular_pocket_path": "semicircle_lead_in")";
  auto with = [&](const std::string& v) {
    return REPLACE(m, anchor, std::string(anchor) + ",\n    \"g72_first_hole\": " + v);
  };
  const std::pair<const char*, sim::setup::BoltLineFirstHole> values[] = {
      {"\"unset\"", sim::setup::BoltLineFirstHole::kUnset},
      {"\"at_start_point\"", sim::setup::BoltLineFirstHole::kAtStartPoint},
      {"\"one_spacing_from_start\"", sim::setup::BoltLineFirstHole::kOneSpacingFromStart}};
  for (const auto& [text, value] : values) {
    auto f = parseMachineFile(with(text));
    CAM_ASSERT(f.ok());
    CAM_EXPECT(f.value().profile.g72FirstHole == value);
    CAM_EXPECT(writeMachineFile(f.value()).find(std::string("\"g72_first_hole\": ") + text) != std::string::npos);
    machineRoundTrip(with(text));
  }
  EXPECT_MACHINE_ERROR(with("\"first\""), ErrorCode::kInvalidArgument, "g72_first_hole: unknown value \"first\"");
  EXPECT_MACHINE_ERROR(with("true"), ErrorCode::kParse, "g72_first_hole");
}

// shop_rules.positioning_feed: optional when reading (absent = unset), a feed in mm/min > 0 or
// "unset"; always written.
CAM_TEST(HsimSetup, PositioningFeedKey) {
  const std::string m = testMachineText();
  const std::string anchor = R"("d_must_match_t": true, "positioning_feed": 7620})";
  auto with = [&](const std::string& v) {
    return REPLACE(m, anchor, v.empty() ? std::string(R"("d_must_match_t": true})")
                                        : std::string(R"("d_must_match_t": true, "positioning_feed": )") + v + "}");
  };
  auto set = parseMachineFile(m);
  CAM_ASSERT(set.ok());
  CAM_EXPECT(set.value().shopRules.positioningFeed == 7620.0);
  CAM_EXPECT(writeMachineFile(set.value()).find(R"("positioning_feed": 7620})") != std::string::npos);
  machineRoundTrip(m);
  auto absent = parseMachineFile(with(""));
  CAM_ASSERT(absent.ok());
  CAM_EXPECT(!absent.value().shopRules.positioningFeed.has_value());
  CAM_EXPECT(writeMachineFile(absent.value()).find(R"("positioning_feed": "unset")") != std::string::npos);
  auto unset = parseMachineFile(with("\"unset\""));
  CAM_ASSERT(unset.ok());
  CAM_EXPECT(!unset.value().shopRules.positioningFeed.has_value());
  machineRoundTrip(with("\"unset\""));
  auto fractional = parseMachineFile(with("2999.5"));
  CAM_ASSERT(fractional.ok());
  CAM_EXPECT(fractional.value().shopRules.positioningFeed == 2999.5);
  machineRoundTrip(with("2999.5"));
  EXPECT_MACHINE_ERROR(with("0"), ErrorCode::kInvalidArgument, "shop_rules.positioning_feed: must be > 0");
  EXPECT_MACHINE_ERROR(with("-5"), ErrorCode::kInvalidArgument, "shop_rules.positioning_feed: out of range");
  EXPECT_MACHINE_ERROR(with("\"fast\""), ErrorCode::kParse,
                       "shop_rules.positioning_feed: expected a feed in mm/min or \"unset\"");
  EXPECT_MACHINE_ERROR(with("true"), ErrorCode::kParse, "shop_rules.positioning_feed: expected a feed");
}

// block_delete: true / false (a fixed switch) or "either" (the operator may run it on or off);
// "either" is written back as "either".
CAM_TEST(HsimSetup, BlockDeleteEither) {
  const std::string m = testMachineText();
  auto fixed = parseMachineFile(m);
  CAM_ASSERT(fixed.ok());
  CAM_EXPECT(fixed.value().profile.blockDelete && !fixed.value().profile.blockDeleteEither);
  auto off = parseMachineFile(REPLACE(m, R"("block_delete": true,)", R"("block_delete": false,)"));
  CAM_ASSERT(off.ok());
  CAM_EXPECT(!off.value().profile.blockDelete && !off.value().profile.blockDeleteEither);
  const std::string eitherText = REPLACE(m, R"("block_delete": true,)", R"("block_delete": "either",)");
  auto either = parseMachineFile(eitherText);
  CAM_ASSERT(either.ok());
  CAM_EXPECT(either.value().profile.blockDeleteEither);
  CAM_EXPECT(writeMachineFile(either.value()).find(R"("block_delete": "either",)") != std::string::npos);
  CAM_EXPECT(writeMachineFile(fixed.value()).find(R"("block_delete": true,)") != std::string::npos);
  machineRoundTrip(eitherText);
}

CAM_TEST(HsimSetup, ToolChangerKey) {
  const std::string m = testMachineText();
  const std::string anchor =
      R"("tool_changer": {"type": "umbrella", "pockets": 20, "center_in": [-230, 0], "center_parked": [-500, 0], "diameter": 400, "underside_z": -60},
)";
  auto with = [&](const std::string& v) { return REPLACE(m, anchor, v); };
  auto set = parseMachineFile(m);
  CAM_ASSERT(set.ok());
  CAM_ASSERT(set.value().toolChanger.has_value());
  const ToolChangerSpec& tc = *set.value().toolChanger;
  CAM_EXPECT(tc.type == ToolChangerType::kUmbrella && tc.pockets == 20);
  CAM_EXPECT(tc.centerIn.x == -230 && tc.centerIn.y == 0 && tc.centerParked.x == -500 && tc.centerParked.y == 0);
  CAM_EXPECT(tc.diameter == 400 && tc.undersideZ == -60);
  machineRoundTrip(m);
  // The writer writes the type from ToolChangerSpec::type through the reader's own name table
  // (not a literal), and reading it back gives the same type.
  CAM_EXPECT(std::string(toolChangerTypeName(ToolChangerType::kUmbrella)) == "umbrella");
  const std::string written = writeMachineFile(set.value());
  CAM_EXPECT(written.find(std::string("\"tool_changer\": {\"type\": \"") +
                          toolChangerTypeName(tc.type) + "\"") != std::string::npos);
  auto reread = parseMachineFile(written);
  CAM_ASSERT(reread.ok() && reread.value().toolChanger.has_value());
  CAM_EXPECT(reread.value().toolChanger->type == tc.type);
  // Absent: no tool changer, and the writer leaves the key out.
  auto absent = parseMachineFile(with(""));
  CAM_ASSERT(absent.ok());
  CAM_EXPECT(!absent.value().toolChanger.has_value());
  CAM_EXPECT(writeMachineFile(absent.value()).find("tool_changer") == std::string::npos);
  machineRoundTrip(with(""));
  auto line = [](const std::string& body) { return "  \"tool_changer\": {" + body + "},\n"; };
  const std::string ok = R"("type": "umbrella", "pockets": 20, "center_in": [-230, 0], "center_parked": [-500, 0], "diameter": 400)";
  EXPECT_MACHINE_ERROR(with(line(ok)), ErrorCode::kParse, "tool_changer.underside_z: missing");
  EXPECT_MACHINE_ERROR(with(line(ok + R"(, "underside_z": -60, "speed": 1)")), ErrorCode::kParse,
                       "tool_changer.speed: unknown field");
  EXPECT_MACHINE_ERROR(with(line(REPLACE(ok, R"("pockets": 20)", R"("pockets": 24)") + R"(, "underside_z": -60)")),
                       ErrorCode::kInvalidArgument, "tool_changer.pockets: must equal tool_capacity (20)");
  EXPECT_MACHINE_ERROR(with(line(REPLACE(ok, R"("umbrella")", R"("side_mount")") + R"(, "underside_z": -60)")),
                       ErrorCode::kInvalidArgument, "tool_changer.type: unknown value");
  EXPECT_MACHINE_ERROR(with(line(REPLACE(ok, "[-230, 0]", "[-230, 0, 0]") + R"(, "underside_z": -60)")),
                       ErrorCode::kParse, "tool_changer.center_in: expected [x, y]");
  EXPECT_MACHINE_ERROR(with(line(REPLACE(ok, R"("diameter": 400)", R"("diameter": 0)") + R"(, "underside_z": -60)")),
                       ErrorCode::kInvalidArgument, "tool_changer.diameter: must be > 0");
  EXPECT_MACHINE_ERROR(REPLACE(m, "  \"tool_change_position\": [0, 0, 0],\n", ""), ErrorCode::kInvalidArgument,
                       "tool_changer: needs tool_change_position");
  // Placeholders: a field, an enclosing object, or a part of a field.
  MachineFile f = set.value();
  CAM_EXPECT(!isPlaceholder(f, "tool_changer.diameter"));
  f.placeholders = {{"tool_changer.diameter", "not measured"}, {"tool_changer.center_in[0]", "x only"}};
  CAM_EXPECT(isPlaceholder(f, "tool_changer.diameter"));
  CAM_EXPECT(isPlaceholder(f, "tool_changer.center_in"));
  CAM_EXPECT(!isPlaceholder(f, "tool_changer.center_parked"));
  CAM_EXPECT(!isPlaceholder(f, "tool_changer.diameter_x"));
  f.placeholders = {{"tool_changer", "all of it"}};
  CAM_EXPECT(isPlaceholder(f, "tool_changer.underside_z"));
  // The shop file: every geometry value a placeholder.
  auto shop = parseMachineFile(shopMachineText());
  CAM_ASSERT(shop.ok());
  CAM_ASSERT(shop.value().toolChanger.has_value());
  CAM_EXPECT(shop.value().toolChanger->pockets == 20);
  for (const char* k : {"tool_changer.center_in", "tool_changer.center_parked", "tool_changer.diameter",
                        "tool_changer.underside_z"})
    CAM_EXPECT(isPlaceholder(shop.value(), k));
}

// The vacuum-table template: same scheme as shop_template, the stock on the measured vacuum
// plate (25 x 18 x 3/4 in) and the vacuum switch box, which stands taller than the stock top.
CAM_TEST(HsimSetup, ShopVacuumTemplateLoads) {
  auto r = parseJobFile(jobText("shop_vacuum_template"));
  if (!r.ok()) testing::reportFailure(__FILE__, __LINE__, r.error().message);
  CAM_ASSERT(r.ok());
  const JobFile& j = r.value();
  CAM_EXPECT(j.machineId == "shop-haas-vmc");
  CAM_EXPECT(j.toolLengthReference.kind == ToolLengthReferenceKind::kReferenceTool);
  CAM_ASSERT(j.fixtures.size() == 2);
  const Box3& plate = j.fixtures[0].shape.box;
  CAM_EXPECT(j.fixtures[0].kind == FixtureKind::kPlate);
  CAM_EXPECT_NEAR(plate.max.x - plate.min.x, 25.0 * 25.4, 1e-9);
  CAM_EXPECT_NEAR(plate.max.y - plate.min.y, 18.0 * 25.4, 1e-9);
  CAM_EXPECT_NEAR(plate.max.z - plate.min.z, 0.75 * 25.4, 1e-9);
  CAM_EXPECT_NEAR(plate.max.z, j.stock.min.z, 1e-9);  // the stock lies on the plate
  CAM_EXPECT(j.fixtures[1].shape.box.max.z > j.stock.max.z);
  bool fixturePlaceholders = false;
  for (const auto& p : j.placeholders) fixturePlaceholders |= p.field == "fixtures[0]" || p.field == "fixtures[1]";
  CAM_EXPECT(fixturePlaceholders);
  auto again = parseJobFile(writeJobFile(j));
  CAM_ASSERT(again.ok());
  CAM_EXPECT(again.value().fixtures.size() == 2);
}

// The InfiMaker K1 placeholder (RFC 0010): a table-table B/C machine loads in hsim.machine/3,
// every published or guessed value is marked, and the file round-trips through the writer.
// Loading is all it does: the machine model still refuses rotary joints.
CAM_TEST(HsimSetup, InfimakerK1PlaceholderLoads) {
  auto r = parseMachineFile(testing::readDataFile("fixtures/hsim/machines/infimaker_k1.machine.json"));
  if (!r.ok()) testing::reportFailure(__FILE__, __LINE__, r.error().message);
  CAM_ASSERT(r.ok());
  const MachineFile& f = r.value();
  const MachineDefinition& m = f.machine;
  CAM_EXPECT(f.id == "infimaker-k1");
  CAM_EXPECT(m.kinematicType == KinematicType::kTableTable);
  CAM_EXPECT(m.workpieceLink == "platter");
  CAM_EXPECT(m.toolCapacity == 6);
  CAM_EXPECT(!f.toolChanger.has_value());  // no umbrella changer: the K1's changer is not expressible yet
  CAM_ASSERT(m.links.size() == 6);
  const Link& b = m.links[2];
  CAM_EXPECT(b.address == "B" && b.joint.type == JointType::kRotary && !b.joint.continuous);
  CAM_EXPECT_NEAR(b.joint.min, degToRad(-30.0), 1e-12);
  CAM_EXPECT_NEAR(b.joint.max, degToRad(110.0), 1e-12);
  const Link& c = m.links[3];
  CAM_EXPECT(c.address == "C" && c.joint.type == JointType::kRotary && c.joint.continuous);
  CAM_EXPECT(c.parent == "trunnion");
  // Every published or guessed value is marked; with any placeholder every run is "cannot verify".
  for (const char* k : {"controller", "max_spindle_rpm", "tool_capacity", "links[2].joint.origin",
                        "links[2].joint.min_deg", "links[2].joint.max_deg", "links[3].joint.origin",
                        "links[3].joint.continuous", "links[4].joint.min", "links[1].joint.min", "links[5].joint.min",
                        "capabilities.tool_center_point", "spindle.gauge_point", "bodies[0].radius",
                        "controller_profile.control", "kinematic_type"})
    if (!isPlaceholder(f, k)) testing::reportFailure(__FILE__, __LINE__, std::string("K1 value not marked: ") + k);
  auto again = parseMachineFile(writeMachineFile(f));
  if (!again.ok()) testing::reportFailure(__FILE__, __LINE__, again.error().message);
  CAM_ASSERT(again.ok());
  CAM_EXPECT(again.value().placeholders.size() == f.placeholders.size());
  CAM_EXPECT(again.value().machine.kinematicType == KinematicType::kTableTable);
}

// Finding H: the two examples in docs/formats/hsim-setup.md, copied verbatim (machine file and
// job file). They must parse: a reader copying the doc gets a valid file. Keep in step with the
// doc (the machine example lacked required controller_profile keys).
namespace {
const char* kDocMachine = R"DOC(
{
  "schema": "hsim.machine/3",
  "units": "mm",
  "id": "shop-haas-vmc",
  "name": "Shop Haas VMC",
  "description": "free text (optional)",
  "controller": "haas",
  "max_spindle_rpm": 8100,
  "tool_capacity": 20,
  "capabilities": {"cycles": ["G73", "G81", "G82", "G83", "G84", "G85"],
                   "cutter_compensation": true, "arcs_ijk_incremental": true,
                   "max_arc_sweep_deg": 0, "tilted_plane": false,
                   "tool_center_point": false, "inverse_time_feed": false},
  "links": [
    {"name": "base", "parent": "", "address": "", "joint": {"type": "fixed"}},
    {"name": "saddle", "parent": "base", "address": "Y",
     "joint": {"type": "linear", "axis": [0, -1, 0], "min": -406, "max": 0,
               "max_feed": 12700, "rapid_rate": 25400}},
    {"name": "table", "parent": "saddle", "address": "X",
     "joint": {"type": "linear", "axis": [-1, 0, 0], "min": -762, "max": 0,
               "max_feed": 12700, "rapid_rate": 25400}},
    {"name": "head", "parent": "base", "address": "Z",
     "joint": {"type": "linear", "axis": [0, 0, 1], "min": -508, "max": 0,
               "max_feed": 12700, "rapid_rate": 25400}}
  ],
  "spindle": {"link": "head", "gauge_point": [0, 0, 0], "tool_direction": [0, 0, -1]},
  "workpiece_link": "table",
  "kinematic_type": "three_axis",
  "tool_change_position": [0, 0, 0],
  "tool_changer": {"type": "umbrella", "pockets": 20, "center_in": [-279, 0], "center_parked": [-533, 0],
                   "diameter": 683, "underside_z": -22.2},
  "bodies": [
    {"name": "table", "link": "table", "shape": "box", "min": [-838, -381, -710], "max": [76, -25, -610]},
    {"name": "spindle_nose", "link": "head", "shape": "cylinder",
     "base_center": [0, 0, 0], "axis": [0, 0, 1], "radius": 70, "length": 120}
  ],
  "controller_profile": {
    "control": "Haas classic control, software M15.xx",
    "power_up_units": "mm",
    "d_offset_measure": "diameter",
    "comp_startup": "type_a",
    "comp_style": "fanuc",
    "g73_retract": 0.5,
    "g83_clearance": 1.0,
    "g83_retract_above_r": 0,
    "arc_radius_tolerance": 0.002,
    "block_delete": true,
    "max_subprogram_nesting": 4,
    "comp_max_non_plane_blocks": 1,
    "dwell_p_without_decimal": "milliseconds",
    "skip_same_tool_change": "on",
    "g76_g77_shift": "x_minus",
    "coordinate_system": "haas",
    "g154_selects_work_offset": "unset",
    "optional_stop": "unset",
    "g28_cancels_length_offset": "unset",
    "tool_change_xy": "unset",
    "circular_pocket_path": "unset",
    "g53_ignores_length_offset": "unset",
    "g72_first_hole": "unset"
  },
  "timing": {"axis_acceleration": [2500, 2500, 2500], "tool_change_seconds": 4.2,
             "spindle_start_seconds": 2.0, "spindle_stop_seconds": 1.5},
  "shop_rules": {"h_must_match_t": true, "d_must_match_t": true, "positioning_feed": 7620},
  "placeholders": [{"field": "links[1].joint.min", "note": "Y travel not measured yet"}]
}
)DOC";
const char* kDocJob = R"DOC(
{
  "schema": "hsim.job/3",
  "units": "mm",
  "description": "100 x 60 x 20 part in a 6 inch vise (optional)",
  "machine_id": "shop-haas-vmc",
  "work_offsets": {"G54": [-350.0, -200.0, -400.0], "G154 P1": [-120.5, -80.0, -410.0]},
  "length_offsets": {"1": {"geometry": 95.0, "wear": -0.02}},
  "diameter_offsets": {"1": {"geometry": 10.0, "wear": 0.0}},
  "tool_library": {
    "schema": "cam.tools/1",
    "units": "mm",
    "tools": [
      {"id": "t1", "number": 1, "description": "10 mm 3FL flat end mill",
       "cutter": {"shape": "flat", "diameter": 10.0, "flute_length": 22.0,
                  "shank_diameter": 10.0, "overall_length": 75.0},
       "holder": {"name": "CT40 ER32 collet chuck",
                  "profile": [[22.0, 0.0], [31.75, 15.0], [31.75, 35.0], [20.0, 60.0]]},
       "stick_out": 35.0, "gauge_length": 95.0}
    ]
  },
  "setup_wcs": "G54",
  "stock": {"min": [0.0, 0.0, -20.0], "max": [100.0, 60.0, 0.0]},
  "fixtures": [
    {"name": "fixed jaw", "kind": "vise_jaw", "do_not_cut": true,
     "shape": "box", "min": [-30.0, -20.0, -100.0], "max": [130.0, 0.0, -5.0]},
    {"name": "stop pin", "kind": "plate", "do_not_cut": true,
     "shape": "cylinder", "base_center": [-10, 30, -20], "axis": [0, 0, 1], "radius": 4, "length": 15}
  ],
  "subprograms": [{"number": 1000, "path": "O1000.nc"}],
  "tool_length_reference": {"kind": "table_setter", "setter_top_z": -305.0},
  "length_check_tolerance": 0.05,
  "g52_at_start": [0.0, 0.0, 0.0],
  "boring_bars": [],
  "placeholders": [{"field": "tool_length_reference.setter_top_z", "note": "not measured yet"}]
}
)DOC";
}  // namespace

CAM_TEST(Adversarial, DocExamplesParse) {
  auto m = cam::sim::setup::parseMachineFile(kDocMachine);
  if (!m.ok()) std::printf("doc machine example: %s\n", m.error().message.c_str());
  CAM_EXPECT(m.ok());
  auto j = cam::sim::setup::parseJobFile(kDocJob);
  if (!j.ok()) std::printf("doc job example: %s\n", j.error().message.c_str());
  CAM_EXPECT(j.ok());
}

// Finding I: writeJobFile writes the tools sorted by id ("t1" < "t11" < "t2"), while a tool
// placeholder path indexes the read file's order: the path must follow its tool. vise_basic
// lists t1 t2 t3 t5 t11; written, t11 is tools[1].
CAM_TEST(HsimSetup, ToolPlaceholderPathsFollowTheWrittenToolOrder) {
  auto read = parseJobFile(jobText("vise_basic"));
  CAM_ASSERT(read.ok());
  JobFile j = read.value();
  CAM_ASSERT(j.toolFileNumbers == (std::vector<int>{1, 2, 3, 5, 11}));
  j.placeholders.push_back({"tool_library.tools[4].stick_out", "T11 stick-out not measured"});
  j.placeholders.push_back({"tool_library.tools[1].gauge_length", "T2 gauge length not measured"});
  const std::string text = writeJobFile(j);
  CAM_EXPECT(text.find("\"tool_library.tools[1].stick_out\"") != std::string::npos);    // t11
  CAM_EXPECT(text.find("\"tool_library.tools[2].gauge_length\"") != std::string::npos); // t2
  auto again = parseJobFile(text);
  CAM_ASSERT(again.ok());
  const JobFile& k = again.value();
  CAM_ASSERT(k.placeholders.size() == 2 && k.toolFileNumbers == (std::vector<int>{1, 11, 2, 3, 5}));
  CAM_EXPECT(k.toolFileNumbers[1] == 11 && k.toolFileNumbers[2] == 2);
  // Written again: stable.
  CAM_EXPECT(writeJobFile(k) == text);
  // A JobFile built in code (no file order): paths index JobFile::tools (T order).
  JobFile c = read.value();
  c.toolFileNumbers.clear();
  c.placeholders = {{"tool_library.tools[4].stick_out", "T11"}};
  CAM_EXPECT(writeJobFile(c).find("\"tool_library.tools[1].stick_out\"") != std::string::npos);
}
