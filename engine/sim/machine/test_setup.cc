// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
#include "engine/sim/machine/test_setup.h"

#include <cstdio>
#include <memory>

#include "engine/fakes/fake_collision_world.h"

namespace cam::sim::machine::testing {
namespace {

Link linear(const char* name, const char* parent, const char* address, Vec3 axis, const LinearAxisLimits& l) {
  Link k;
  k.name = name;
  k.parent = parent;
  k.address = address;
  k.joint.type = JointType::kLinear;
  k.joint.axis = axis;
  k.joint.min = l.min;
  k.joint.max = l.max;
  k.joint.maxFeed = l.maxFeed;
  k.joint.rapidRate = l.rapidRate;
  return k;
}

Tool tool(int n, double dia, double flutes, double stickOut, double gauge, std::vector<Vec2> holder) {
  Tool t;
  t.id = ToolId{"t" + std::to_string(n)};
  t.number = n;
  t.lengthOffset = n;
  t.diameterOffset = n;
  t.assembly.cutter.shape = CutterShape::kFlat;
  t.assembly.cutter.diameter = dia;
  t.assembly.cutter.fluteLength = flutes;
  t.assembly.cutter.shankDiameter = dia;
  t.assembly.cutter.overallLength = stickOut + 30;
  t.assembly.stickOut = stickOut;
  t.assembly.gaugeLength = gauge;
  t.assembly.holder.name = "stepped holder";
  t.assembly.holder.profile = std::move(holder);
  return t;
}

setup::FixtureSpec fixture(const char* name, setup::FixtureKind kind, Vec3 lo, Vec3 hi) {
  setup::FixtureSpec f;
  f.name = name;
  f.kind = kind;
  f.shape.kind = setup::ShapeKind::kBox;
  f.shape.box = Box3{lo, hi};
  return f;
}

}  // namespace

setup::Setup viseSetup() {
  setup::Setup s;
  setup::MachineFile& mf = s.machine;
  mf.id = "test-vmc-synthetic";
  MachineDefinition& m = mf.machine;
  m.name = "synthetic test VMC";
  m.x = {-762, 0, 16500, 25400};
  m.y = {-406, 0, 16500, 25400};
  m.z = {-508, 0, 16500, 25400};
  m.maxSpindleRpm = 12000;
  m.toolCapacity = 20;
  m.capabilities.cycles = {"G73", "G81", "G82", "G83", "G84", "G85"};
  Link base;
  base.name = "base";
  m.links = {base, linear("saddle", "base", "Y", {0, -1, 0}, m.y), linear("table", "saddle", "X", {-1, 0, 0}, m.x),
             linear("head", "base", "Z", {0, 0, 1}, m.z)};
  m.spindle.link = "head";
  m.spindle.gaugePoint = {0, 0, 0};
  m.spindle.toolDirection = {0, 0, -1};
  m.workpieceLink = "table";
  m.kinematicType = KinematicType::kThreeAxis;
  m.toolChangePosition = Vec3{0, 0, 0};
  setup::Shape nose;
  nose.kind = setup::ShapeKind::kCylinder;
  nose.baseCenter = {0, 0, 0};
  nose.axis = {0, 0, 1};
  nose.radius = 70;
  nose.length = 120;
  m.bodies.push_back(MachineBody{"spindle_nose", "head", setup::tessellate(nose).value(), Frame::identity()});
  mf.bodies.push_back(setup::BodySpec{"spindle_nose", "head", nose});
  mf.profile.control = "synthetic";
  mf.profile.dOffsetMeasure = setup::DOffsetMeasure::kDiameter;
  mf.profile.compStartup = CompStartup::kTypeA;
  mf.profile.compStyle = setup::CompStyle::kFanuc;
  mf.profile.g73Retract = 0.5;
  mf.profile.g83Clearance = 1.0;
  mf.profile.arcRadiusTolerance = 0.002;
  mf.profile.maxSubprogramNesting = 4;
  mf.profile.compMaxNonPlaneBlocks = 1;
  mf.profile.dwellPWithoutDecimal = setup::DwellPWithoutDecimal::kMilliseconds;
  // As fixtures/hsim test_vmc (machine format 3).
  mf.profile.g76G77Shift = setup::BoringShift::kXMinus;
  mf.profile.coordinateSystem = setup::CoordinateSystemStyle::kHaas;
  mf.profile.g154SelectsWorkOffset = setup::YesNoSetting::kYes;
  mf.profile.optionalStop = setup::OnOffSetting::kOn;

  setup::JobFile& j = s.job;
  j.machineId = mf.id;
  j.workOffsets = {{"G54", {-350, -200, -400}}};
  j.lengthOffsets = {{1, {95, 0}}, {3, {115, 0}}, {5, {60, 0}}};
  j.diameterOffsets = {{1, {10, 0}}, {3, {6.8, 0}}, {5, {10, 0}}};
  j.tools = {tool(1, 10, 22, 35, 95, {{31.75, 0}, {31.75, 25}, {20, 25}, {20, 60}}),
             tool(3, 6.8, 50, 55, 115, {{20, 0}, {20, 60}}), tool(5, 10, 15, 20, 60, {{16, 0}, {16, 40}})};
  j.setupWcs = "G54";
  j.g52AtStart = Vec3{0, 0, 0};
  j.stock = Box3{{0, 0, -20}, {100, 60, 0}};
  using K = setup::FixtureKind;
  j.fixtures = {fixture("fixed jaw", K::kViseJaw, {-30, -20, -100}, {130, 0, -5}),
                fixture("moving jaw", K::kViseJaw, {-30, 60, -100}, {130, 80, -5}),
                fixture("front parallel", K::kParallel, {-10, 2, -30}, {110, 8, -20}),
                fixture("back parallel", K::kParallel, {-10, 52, -30}, {110, 58, -20}),
                fixture("vise base", K::kViseBody, {-30, 0, -100}, {130, 60, -30})};
  return s;
}

MachineDefinition tableTableMachine() {
  constexpr double kDeg = 3.141592653589793 / 180.0;
  MachineDefinition m;
  m.name = "synthetic table-table B/C";
  m.x = {-150, 150, 5000, 10000};
  m.y = {-100, 100, 5000, 10000};
  m.z = {0, 200, 5000, 10000};
  m.maxSpindleRpm = 20000;
  m.toolCapacity = 6;
  Link base;
  base.name = "base";
  Link b;
  b.name = "trunnion";
  b.parent = "saddle";
  b.address = "B";
  b.joint.type = JointType::kRotary;
  b.joint.axis = {0, 1, 0};
  b.joint.origin = {0, 0, 0};
  b.joint.min = -30 * kDeg;
  b.joint.max = 110 * kDeg;
  b.joint.maxFeed = 1000 * kDeg;
  b.joint.rapidRate = 2000 * kDeg;
  Link c;
  c.name = "platter";
  c.parent = "trunnion";
  c.address = "C";
  c.joint.type = JointType::kRotary;
  c.joint.axis = {0, 0, 1};
  c.joint.origin = {0, 0, 0};
  c.joint.continuous = true;
  c.joint.maxFeed = 2000 * kDeg;
  c.joint.rapidRate = 3600 * kDeg;
  m.links = {base, linear("saddle", "base", "Y", {0, -1, 0}, m.y), b, c,
             linear("carriage", "base", "X", {1, 0, 0}, m.x), linear("head", "carriage", "Z", {0, 0, 1}, m.z)};
  m.spindle.link = "head";
  m.spindle.gaugePoint = {0, 0, 150};
  m.spindle.toolDirection = {0, 0, -1};
  m.workpieceLink = "platter";
  m.kinematicType = KinematicType::kTableTable;
  auto cyl = [](Vec3 base, double r, double len) {
    setup::Shape s;
    s.kind = setup::ShapeKind::kCylinder;
    s.baseCenter = base;
    s.axis = {0, 0, 1};
    s.radius = r;
    s.length = len;
    return setup::tessellate(s).value();
  };
  auto box = [](Vec3 lo, Vec3 hi) {
    setup::Shape s;
    s.kind = setup::ShapeKind::kBox;
    s.box = Box3{lo, hi};
    return setup::tessellate(s).value();
  };
  m.bodies.push_back(MachineBody{"platter", "platter", cyl({0, 0, -20}, 60, 20), Frame::identity()});
  m.bodies.push_back(MachineBody{"cradle", "trunnion", box({-70, -70, -70}, {70, 70, -40}), Frame::identity()});
  m.bodies.push_back(MachineBody{"nose", "head", cyl({0, 0, 150}, 30, 80), Frame::identity()});
  m.bodies.push_back(MachineBody{"head", "head", box({-60, -60, 230}, {60, 60, 400}), Frame::identity()});
  return m;
}

ToolAssembly rotaryTestTool() {
  ToolAssembly a;
  a.cutter.shape = CutterShape::kFlat;
  a.cutter.diameter = 10;
  a.cutter.fluteLength = 20;
  a.cutter.shankDiameter = 10;
  a.cutter.overallLength = 60;
  a.stickOut = 30;
  a.gaugeLength = 80;
  a.holder.name = "test holder";
  a.holder.profile = {{16, 0}, {16, 50}};
  return a;
}

setup::FixtureSpec boxFixture(const char* name, Vec3 lo, Vec3 hi) {
  return fixture(name, setup::FixtureKind::kViseJaw, lo, hi);
}

RotaryModelInput tableTableInput(const MachineDefinition& machine, bool tool, bool stock) {
  RotaryModelInput in;
  in.machine = &machine;
  in.fixtures = {boxFixture("vise", {-30, -20, 0}, {30, 20, 40})};
  if (stock) {
    setup::Shape s;
    s.kind = setup::ShapeKind::kBox;
    s.box = Box3{{-15, -10, 40}, {15, 10, 55}};
    in.stock = setup::tessellate(s).value();
  }
  in.partOnWorkpieceLink = Frame::identity();
  if (tool) in.tool = rotaryTestTool();
  return in;
}

setup::Setup tableTableSetup() {
  setup::Setup s = viseSetup();   // controller profile of the synthetic VMC
  s.machine.id = "test-table-table";
  s.machine.bodies.clear();
  MachineDefinition m = tableTableMachine();
  m.z = {-200, 200, 5000, 10000};
  for (auto& l : m.links)
    if (l.address == "Z") {
      l.joint.min = -200;
      l.joint.max = 200;
    }
  m.toolChangePosition = Vec3{0, 0, 200};
  s.machine.machine = m;
  setup::JobFile& j = s.job;
  j.machineId = s.machine.id;
  j.workOffsets = {{"G54", {0, 0, -150}}};
  j.lengthOffsets = {{1, {80, 0}}};
  j.diameterOffsets = {{1, {10, 0}}};
  Tool t;
  t.id = ToolId{"t1"};
  t.number = 1;
  t.lengthOffset = 1;
  t.diameterOffset = 1;
  t.assembly = rotaryTestTool();
  j.tools = {t};
  j.stock = Box3{{-25, -25, 40}, {25, 25, 60}};
  j.fixtures = {boxFixture("vise", {-15, -15, 0}, {15, 15, 40})};
  return s;
}

RotaryRunOptions rotaryRunOptions() {
  RotaryRunOptions o;
  o.interp.rotaryAxes["B"] = {RotaryInterpolation::kJointLinear, RotaryWrap::kNotContinuous};
  o.interp.rotaryAxes["C"] = {RotaryInterpolation::kJointLinear, RotaryWrap::kShortestPath};
  o.interp.rapidPath = RapidPath::kSynchronized;
  o.interp.rotaryFeedG94 = RotaryFeedG94::kCombinedDegMm;
  o.interp.rotaryStart = {{"B", 0.0}, {"C", 0.0}};
  o.sim.rotaryAxes = o.interp.rotaryAxes;
  o.sim.rapidPath = o.interp.rapidPath;
  o.sim.workOffsetPose = {{"B", 0.0}, {"C", 0.0}};
  o.sim.initialRotary = {{"B", 0.0}, {"C", 0.0}};
  o.sim.initialPosition = Vec3{0, 0, 200};
  o.sim.toolChangeXY = ToolChangeXY::kStay;
  return o;
}

Result<MachineSimResult> runRotaryText(const setup::Setup& setup, const std::string& program,
                                       const CollisionWorldFactory& factory, const RotaryRunOptions& options) {
  auto inputs = setup::buildSimulationInputs(setup, {});
  if (!inputs.ok()) return inputs.error();
  InterpOptions iopt = inputs.value().options;
  iopt.mainProgramName = "";
  iopt.rotaryAxes = options.interp.rotaryAxes;
  iopt.rapidPath = options.interp.rapidPath;
  iopt.rotaryFeedG94 = options.interp.rotaryFeedG94;
  iopt.rotaryStart = options.interp.rotaryStart;
  auto interp = interpret(program, iopt);
  if (!interp.ok()) {
    MachineSimResult r;
    Issue is;
    is.message = "cannot verify: the interpreter stopped: " + interp.error().message;
    r.issues.push_back(is);
    r.status = RunStatus::kCannotVerify;
    return r;
  }
  MachineSimInput in;
  in.setup = &setup;
  in.assemblies = &inputs.value().assemblies;
  in.interp = &interp.value();
  in.interpOptions = &iopt;
  in.mainText = program;
  return simulateOnMachine(in, factory, options.sim);
}

CollisionWorldFactory fakeFactory() {
  return [] { return std::unique_ptr<CollisionWorld>(new fakes::FakeCollisionWorld()); };
}

Result<MachineSimResult> runText(const setup::Setup& setup, const std::string& program,
                                 const CollisionWorldFactory& factory, const SimOptions& options) {
  return runProgramOnMachine(setup, program, "", {}, factory, options);
}

const Issue* findIssue(const MachineSimResult& r, IssueKind kind, int line) {
  for (const auto& is : r.issues)
    if (is.kind == kind && is.line == line) return &is;
  return nullptr;
}

std::string describe(const MachineSimResult& r) {
  std::string s = std::string(runStatusName(r.status)) + " (" + std::to_string(r.simulatedMotions) + "/" +
                  std::to_string(r.interpretedMotions) + " motions)\n";
  for (const auto& is : r.issues) s += std::string("  [") + severityName(is.severity) + "] " + is.message + "\n";
  return s;
}

std::string program(const std::vector<std::string>& lines) {
  std::string s = "%\n";
  for (const auto& l : lines) s += l + "\n";
  return s + "%\n";
}

std::string syntheticProgram(long long motions) {
  std::string s = "%\nO0100\nG90 G17 G40 G49 G80 G21\nT1 M06\nG00 G90 G54 X-10. Y2. S8000 M03\nG43 H01 Z25. M08\n";
  long long n = 2;  // the two rapids above
  char buf[96];
  int k = 0;
  while (n < motions - 1) {
    // One pass: rapid to the start, down, then short feed steps along X across the stock.
    const double y = 7.0 + (k % 10) * 5.0;
    const double z = -0.2 * (1 + (k / 10) % 50);
    std::snprintf(buf, sizeof buf, "G00 X-10. Y%.3f\nG01 Z%.3f F2000.\n", y, z);
    s += buf;
    n += 2;
    for (int i = 0; i < 48 && n < motions - 1; ++i, ++n) {
      std::snprintf(buf, sizeof buf, "X%.3f\n", -10.0 + (i + 1) * 120.0 / 48.0);
      s += buf;
    }
    s += "G00 Z5.\n";
    ++n;
    ++k;
  }
  s += "M30\n%\n";
  return s;
}


}  // namespace cam::sim::machine::testing
