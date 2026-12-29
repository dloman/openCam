// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
// Card V11: the rotary machine model (rotary_motion.h) and the rotary sweep (rotary_sweep.h,
// RFC 0010 2.1 / 2.2) on the synthetic table-table B/C machine of test_setup.h, with the FCL
// CollisionWorld (rotated meshes and solids of revolution). Cases: index clear, an index that
// swings a fixture into the spindle nose, a thin body hit only between 1-degree samples (RFC
// fault K09), a near pass (K10), rotary over-travel (K04/K05), the continuous C axis and its wrap
// rules (K12), rapid paths (K13), feed interpolation, stock fail-closed, a head-side rotary, the
// 2.1 bound as a property, level 1 vs reference, and a 3-axis machine through the same model.
#include <cmath>
#include <cstdint>
#include <string>

#include "engine/sim/machine/rotary_motion.h"
#include "engine/sim/machine/rotary_sweep.h"
#include "engine/sim/machine/test_setup.h"
#include "engine/sim/setup/hsim_setup.h"
#include "engine/testing/cam_test.h"

using namespace cam;
using namespace cam::sim::machine;
using cam::sim::machine::testing::boxFixture;
using cam::sim::machine::testing::fclFactory;
using cam::sim::machine::testing::tableTableInput;
using cam::sim::machine::testing::tableTableMachine;

namespace {

constexpr double kDeg = 3.141592653589793 / 180.0;

JointValues at(double x, double y, double z, double bDeg, double cDeg) {
  return {{"X", x}, {"Y", y}, {"Z", z}, {"B", bDeg * kDeg}, {"C", cDeg * kDeg}};
}

RotaryMotion rapid(const JointValues& from, std::map<std::string, RotaryAxisTarget> targets, int line = 1) {
  RotaryMotion m;
  m.rapid = true;
  m.from = from;
  m.targets = std::move(targets);
  m.line = line;
  m.motionIndex = line - 1;
  return m;
}

RotaryAxisTarget deg(double d, bool incremental = false) { return {d * kDeg, incremental}; }
RotaryAxisTarget mm(double v) { return {v, false}; }

int count(const RotaryMotionResult& r, IssueKind kind) {
  int n = 0;
  for (const auto& is : r.issues) n += is.kind == kind;
  return n;
}

const Issue* first(const RotaryMotionResult& r, IssueKind kind) {
  for (const auto& is : r.issues)
    if (is.kind == kind) return &is;
  return nullptr;
}

std::string describe(const RotaryMotionResult& r) {
  std::string s = r.swept ? "swept\n" : "not swept\n";
  for (const auto& is : r.issues) s += std::string("  [") + issueKindName(is.kind) + "] " + is.message + "\n";
  return s;
}

RotaryMachineModel model(const MachineDefinition& m, const RotaryModelInput& in, const SimOptions& opt = {}) {
  auto r = RotaryMachineModel::create(in, fclFactory(), opt);
  if (!r.ok()) std::printf("create: %s\n", r.error().message.c_str());
  return std::move(r).value();
}

}  // namespace

CAM_TEST(RotaryModel, IndexClear) {
  const MachineDefinition m = tableTableMachine();
  SimStats stats;
  SimOptions opt;
  opt.stats = &stats;
  auto mod = model(m, tableTableInput(m, true, true), opt);
  auto r = mod.check(rapid(at(0, 0, 200, 0, 0), {{"B", deg(90)}}));
  CAM_ASSERT(r.ok());
  CAM_EXPECT(r.value().swept);
  CAM_EXPECT(r.value().issues.empty());
  if (!r.value().issues.empty()) std::printf("%s", describe(r.value()).c_str());
  CAM_EXPECT_NEAR(r.value().to.at("B"), 90 * kDeg, 1e-15);
  CAM_EXPECT(r.value().paths.size() == 1 && r.value().paths[0].size() == 1);
  // 2.2 steps were taken, and level 1 skipped most of them.
  CAM_EXPECT(stats.rotarySteps > 100);
  CAM_EXPECT(stats.rotaryLevel1Skipped > 0);
  CAM_EXPECT(stats.rotarySamples < stats.rotarySteps);
}

// K01-like: the B index swings a tall clamp into the spindle nose (no tool loaded).
CAM_TEST(RotaryModel, IndexSwingsFixtureIntoTheNose) {
  const MachineDefinition m = tableTableMachine();
  auto in = tableTableInput(m, false, false);
  in.fixtures.push_back(boxFixture("clamp", {40, -5, 0}, {50, 5, 160}));
  auto mod = model(m, in);
  // At B0 the clamp is 10 mm from the nose: clear.
  auto still = mod.check(rapid(at(0, 0, 0, 0, 0), {}));
  CAM_ASSERT(still.ok());
  CAM_EXPECT(still.value().swept && still.value().issues.empty());
  auto r = mod.check(rapid(at(0, 0, 0, 0, 0), {{"B", deg(-25)}}, 7));
  CAM_ASSERT(r.ok());
  const Issue* is = first(r.value(), IssueKind::kFixtureContact);
  CAM_ASSERT(is != nullptr);
  CAM_EXPECT(is->line == 7);
  CAM_EXPECT(is->bodies == (std::vector<std::string>{"nose", "clamp"}));
  CAM_EXPECT(is->roles == (std::vector<BodyRole>{BodyRole::kSpindleBody, BodyRole::kFixture}));
  CAM_EXPECT(is->severity == Severity::kError);
  // The contact is between B0 and B-25, and the axes say where.
  double b = 1;
  for (const auto& a : is->axes)
    if (a.address == "B") b = a.value;
  CAM_EXPECT(b < 0 && b >= -25 * kDeg);
  // Same with the tool loaded: the clamp meets the tool first or the nose; either way a fixture contact.
  auto withTool = tableTableInput(m, true, false);
  withTool.fixtures.push_back(boxFixture("clamp", {40, -5, 0}, {50, 5, 160}));
  auto mod2 = model(m, withTool);
  auto r2 = mod2.check(rapid(at(0, 0, 0, 0, 0), {{"B", deg(-25)}}));
  CAM_ASSERT(r2.ok());
  CAM_EXPECT(count(r2.value(), IssueKind::kFixtureContact) >= 1);
}

// K09: a 0.02 mm fin on the platter crosses a 0.02 mm wire on the head only between the 1-degree
// samples of a C turn (and between the 2.2 rule's own first samples, about 0.27 deg apart, so
// only the halving finds it). Naive sampling at every degree sees nothing.
CAM_TEST(RotaryModel, ThinBodyBetweenCoarseSamplesIsFound) {
  MachineDefinition m = tableTableMachine();
  // The wire crosses radius 100 at C 0.6 deg (the rule's first samples are 0.25 deg apart here).
  const double yWire = 100.0 * std::sin(0.6 * kDeg);
  cam::sim::setup::Shape wire;
  wire.kind = cam::sim::setup::ShapeKind::kBox;
  wire.box = Box3{{90, yWire - 0.01, 2}, {110, yWire + 0.01, 8}};
  m.bodies.push_back(MachineBody{"wire", "head", cam::sim::setup::tessellate(wire).value(), Frame::identity()});
  auto in = tableTableInput(m, false, false);
  in.fixtures.push_back(boxFixture("fin", {95, -0.01, 0}, {105, 0.01, 10}));

  // Naive: query(0) at C = 0, 1, 2 deg misses; C = 0.6 deg touches (the geometry is real).
  auto kin = KinematicModel::create(m).value();
  auto world = fclFactory()();
  CollisionGeometry gFin, gWire;
  gFin.mesh = cam::sim::setup::tessellate(in.fixtures.back().shape).value();
  gWire.mesh = m.bodies.back().mesh;
  const CollisionBodyId fin = world->addBody("fin", gFin, 0).value();
  const CollisionBodyId w = world->addBody("wire", gWire, 0).value();
  auto touching = [&](double cDeg) {
    auto p = kin.linkPoses(at(0, 0, 0, 0, cDeg)).value();
    const bool posed = world->setPose(fin, p[static_cast<std::size_t>(kin.linkIndex("platter"))]).ok() &&
                       world->setPose(w, p[static_cast<std::size_t>(kin.linkIndex("head"))]).ok();
    CAM_EXPECT(posed);
    return !world->query(0.0).value().empty();
  };
  CAM_EXPECT(!touching(0));
  CAM_EXPECT(!touching(1));
  CAM_EXPECT(!touching(2));
  CAM_EXPECT(touching(0.6));
  CAM_EXPECT(!touching(0.5) && !touching(0.75));

  SimStats stats;
  SimOptions opt;
  opt.rotaryAxes["C"].wrap = RotaryWrap::kShortestPath;
  opt.stats = &stats;
  auto mod = model(m, in, opt);
  auto r = mod.check(rapid(at(0, 0, 0, 0, 0), {{"C", deg(2, true)}}, 3));
  CAM_EXPECT(stats.rotaryRefinements > 0);
  CAM_ASSERT(r.ok());
  const Issue* is = first(r.value(), IssueKind::kFixtureContact);
  CAM_ASSERT(is != nullptr);
  CAM_EXPECT(is->bodies == (std::vector<std::string>{"wire", "fin"}));
  double c = -1;
  for (const auto& a : is->axes)
    if (a.address == "C") c = a.value;
  // Found at 0.6 deg (fin and wire 0.02 mm thick at radius 95..105: within about 0.03 deg).
  CAM_EXPECT(c > 0.57 * kDeg && c < 0.63 * kDeg);
  // Reference path (no level 1) reports the same.
  SimOptions ref = opt;
  ref.referencePath = true;
  ref.stats = nullptr;
  auto mod2 = model(m, in, ref);
  auto r2 = mod2.check(rapid(at(0, 0, 0, 0, 0), {{"C", deg(2, true)}}, 3));
  CAM_ASSERT(r2.ok());
  CAM_EXPECT(r2.value().issues.size() == r.value().issues.size());
  for (std::size_t i = 0; i < r.value().issues.size() && i < r2.value().issues.size(); ++i) {
    CAM_EXPECT(r.value().issues[i].message == r2.value().issues[i].message);
    CAM_EXPECT(r.value().issues[i].distance == r2.value().issues[i].distance);
  }
}

// K10: a post on the platter passes a finger on the head at about 0.9 mm during a C turn: a near
// miss, not a contact.
CAM_TEST(RotaryModel, NearPassDuringIndexIsANearMiss) {
  MachineDefinition m = tableTableMachine();
  cam::sim::setup::Shape finger;
  finger.kind = cam::sim::setup::ShapeKind::kBox;
  finger.box = Box3{{101, -3, 2}, {120, 3, 8}};
  m.bodies.push_back(MachineBody{"finger", "head", cam::sim::setup::tessellate(finger).value(), Frame::identity()});
  auto in = tableTableInput(m, false, false);
  in.fixtures.push_back(boxFixture("post", {90, -5, 0}, {100, 5, 10}));
  SimOptions opt;
  opt.rotaryAxes["C"].wrap = RotaryWrap::kShortestPath;
  auto mod = model(m, in, opt);
  auto r = mod.check(rapid(at(0, 0, 0, 0, -10), {{"C", deg(10)}}));
  CAM_ASSERT(r.ok());
  CAM_EXPECT(r.value().swept);
  CAM_EXPECT(count(r.value(), IssueKind::kFixtureContact) == 0);
  CAM_EXPECT(count(r.value(), IssueKind::kCannotVerify) == 0);
  const Issue* is = first(r.value(), IssueKind::kNearMiss);
  CAM_ASSERT(is != nullptr);
  CAM_EXPECT(is->severity == Severity::kWarning);
  // The first sample inside the near-miss band (as V4 reports the first point along a sweep).
  CAM_EXPECT(is->distance > 0.8 && is->distance <= 2.0);
}

// K04 / K05: B over-travel and under-travel (limits -30 .. 110 deg). Still swept.
CAM_TEST(RotaryModel, RotaryOverTravel) {
  const MachineDefinition m = tableTableMachine();
  auto mod = model(m, tableTableInput(m, true, true));
  auto over = mod.check(rapid(at(0, 0, 200, 0, 0), {{"B", deg(120)}}, 4));
  CAM_ASSERT(over.ok());
  const Issue* is = first(over.value(), IssueKind::kAxisOverTravel);
  CAM_ASSERT(is != nullptr);
  CAM_EXPECT(is->axis == "B" && is->line == 4);
  CAM_EXPECT_NEAR(is->value, 120 * kDeg, 1e-12);
  CAM_EXPECT_NEAR(is->limit, 110 * kDeg, 1e-12);
  CAM_EXPECT(over.value().swept);
  auto under = mod.check(rapid(at(0, 0, 200, 0, 0), {{"B", deg(-35)}}, 5));
  CAM_ASSERT(under.ok());
  is = first(under.value(), IssueKind::kAxisOverTravel);
  CAM_ASSERT(is != nullptr);
  CAM_EXPECT_NEAR(is->limit, -30 * kDeg, 1e-12);
  // Exactly at the limit is fine.
  auto edge = mod.check(rapid(at(0, 0, 200, 0, 0), {{"B", deg(110)}}));
  CAM_ASSERT(edge.ok());
  CAM_EXPECT(count(edge.value(), IssueKind::kAxisOverTravel) == 0);
  // Linear over-travel through the same model.
  auto z = mod.check(rapid(at(0, 0, 100, 0, 0), {{"Z", mm(250)}}));
  CAM_ASSERT(z.ok());
  CAM_EXPECT(count(z.value(), IssueKind::kAxisOverTravel) == 1);
}

// K12: the continuous C axis has no travel limits; absolute words follow the wrap rule.
CAM_TEST(RotaryModel, ContinuousAxisAndWrapRules) {
  const MachineDefinition m = tableTableMachine();
  const JointValues high = at(0, 0, 200, 0, 0);
  {
    auto mod = model(m, tableTableInput(m, true, true));   // wrap unset
    auto r = mod.check(rapid(high, {{"C", deg(90)}}, 12));
    CAM_ASSERT(r.ok());
    CAM_EXPECT(!r.value().swept);
    const Issue* is = first(r.value(), IssueKind::kCannotVerify);
    CAM_ASSERT(is != nullptr);
    CAM_EXPECT(is->line == 12);
    CAM_EXPECT(is->message.find("wrap unset") != std::string::npos);
    // Incremental words need no wrap rule.
    auto inc = mod.check(rapid(high, {{"C", deg(400, true)}}));
    CAM_ASSERT(inc.ok());
    CAM_EXPECT(inc.value().swept && inc.value().issues.empty());
    CAM_EXPECT_NEAR(inc.value().to.at("C"), 400 * kDeg, 1e-12);
    // A limited axis takes absolute words with wrap unset.
    auto b = mod.check(rapid(high, {{"B", deg(45)}}));
    CAM_ASSERT(b.ok());
    CAM_EXPECT(b.value().swept);
  }
  {
    SimOptions opt;
    opt.rotaryAxes["C"].wrap = RotaryWrap::kShortestPath;
    auto mod = model(m, tableTableInput(m, true, true), opt);
    auto r = mod.check(rapid(at(0, 0, 200, 0, 350), {{"C", deg(10)}}));
    CAM_ASSERT(r.ok());
    CAM_EXPECT(r.value().swept && r.value().issues.empty());
    CAM_EXPECT_NEAR(r.value().to.at("C"), 370 * kDeg, 1e-12);   // +20 deg, not -340
    auto back = mod.check(rapid(at(0, 0, 200, 0, 10), {{"C", deg(350)}}));
    CAM_ASSERT(back.ok());
    CAM_EXPECT_NEAR(back.value().to.at("C"), -10 * kDeg, 1e-12);
    auto half = mod.check(rapid(high, {{"C", deg(180)}}));
    CAM_ASSERT(half.ok());
    CAM_EXPECT(!half.value().swept && count(half.value(), IssueKind::kCannotVerify) == 1);
  }
  {
    SimOptions opt;
    opt.rotaryAxes["C"].wrap = RotaryWrap::kUnwound;
    auto mod = model(m, tableTableInput(m, true, true), opt);
    auto r = mod.check(rapid(high, {{"C", deg(720)}}));
    CAM_ASSERT(r.ok());
    CAM_EXPECT(r.value().swept && r.value().issues.empty());   // no travel limit on C
    CAM_EXPECT_NEAR(r.value().to.at("C"), 720 * kDeg, 1e-12);
  }
  for (RotaryWrap w : {RotaryWrap::kSignedDirection, RotaryWrap::kNotContinuous}) {
    SimOptions opt;
    opt.rotaryAxes["C"].wrap = w;
    auto mod = model(m, tableTableInput(m, true, true), opt);
    auto r = mod.check(rapid(high, {{"C", deg(90)}}));
    CAM_ASSERT(r.ok());
    CAM_EXPECT(!r.value().swept && count(r.value(), IssueKind::kCannotVerify) == 1);
  }
  {
    SimOptions opt;
    opt.rotaryAxes["B"].wrap = RotaryWrap::kShortestPath;   // contradiction on a limited axis
    auto mod = model(m, tableTableInput(m, true, true), opt);
    auto r = mod.check(rapid(high, {{"B", deg(30)}}));
    CAM_ASSERT(r.ok());
    CAM_EXPECT(!r.value().swept && count(r.value(), IssueKind::kCannotVerify) == 1);
  }
}

// K13: a rapid moving B with Z depends on the rapid path rule; a feed needs joint_linear.
CAM_TEST(RotaryModel, RapidPathAndFeedInterpolationRules) {
  const MachineDefinition m = tableTableMachine();
  const JointValues from = at(0, 0, 150, 0, 0);
  {
    auto mod = model(m, tableTableInput(m, true, true));
    auto r = mod.check(rapid(from, {{"B", deg(90)}, {"Z", mm(200)}}, 13));
    CAM_ASSERT(r.ok());
    CAM_EXPECT(!r.value().swept);
    const Issue* is = first(r.value(), IssueKind::kCannotVerify);
    CAM_ASSERT(is != nullptr);
    CAM_EXPECT(is->line == 13 && is->message.find("rapid path unset") != std::string::npos);
    RotaryMotion feed = rapid(from, {{"B", deg(10)}});
    feed.rapid = false;
    auto f = mod.check(feed);
    CAM_ASSERT(f.ok());
    CAM_EXPECT(!f.value().swept);
    CAM_EXPECT(first(f.value(), IssueKind::kCannotVerify)->message.find("interpolation unset") != std::string::npos);
    // A linear-only rapid keeps the 3-axis rule: straight and dog-leg both swept.
    auto lin = mod.check(rapid(from, {{"X", mm(20)}, {"Z", mm(180)}}));
    CAM_ASSERT(lin.ok());
    CAM_EXPECT(lin.value().swept && lin.value().paths.size() == 2);
  }
  {
    SimOptions opt;
    opt.rapidPath = RapidPath::kSynchronized;
    opt.rotaryAxes["B"].interpolation = RotaryInterpolation::kJointLinear;
    auto mod = model(m, tableTableInput(m, true, true), opt);
    auto r = mod.check(rapid(from, {{"B", deg(90)}, {"Z", mm(200)}}));
    CAM_ASSERT(r.ok());
    CAM_EXPECT(r.value().swept && r.value().paths.size() == 1 && r.value().paths[0].size() == 1);
    RotaryMotion feed = rapid(from, {{"B", deg(10)}});
    feed.rapid = false;
    auto f = mod.check(feed);
    CAM_ASSERT(f.ok());
    CAM_EXPECT(f.value().swept);
  }
  {
    SimOptions opt;
    opt.rapidPath = RapidPath::kIndependentAxes;
    auto mod = model(m, tableTableInput(m, true, true), opt);
    // B 90 deg at 2000 deg/min (0.045 min) and Z 50 mm at 10000 mm/min (0.005 min): Z first.
    auto r = mod.check(rapid(from, {{"B", deg(90)}, {"Z", mm(200)}}));
    CAM_ASSERT(r.ok());
    CAM_ASSERT(r.value().swept && r.value().paths.size() == 1 && r.value().paths[0].size() == 2);
    const JointLeg& l0 = r.value().paths[0][0];
    CAM_EXPECT(l0.to.at("Z") == 200.0);
    CAM_EXPECT_NEAR(l0.to.at("B"), 0.005 * 2000 * kDeg, 1e-12);
    CAM_EXPECT_NEAR(r.value().paths[0][1].to.at("B"), 90 * kDeg, 1e-15);
  }
}

// Stock under rotation is fail closed (V12/V13 decide it): the flutes inside the stock during a
// C turn is "cannot verify", never a pass and never a guessed issue kind.
CAM_TEST(RotaryModel, StockContactUnderRotationIsCannotVerify) {
  const MachineDefinition m = tableTableMachine();
  auto in = tableTableInput(m, true, false);
  cam::sim::setup::Shape s;
  s.kind = cam::sim::setup::ShapeKind::kBox;
  s.box = Box3{{-15, -10, 40}, {15, 10, 75}};   // the tool tip (z 70 at Z0) is inside it
  in.stock = cam::sim::setup::tessellate(s).value();
  SimOptions opt;
  opt.rotaryAxes["C"].wrap = RotaryWrap::kShortestPath;
  auto mod = model(m, in, opt);
  auto r = mod.check(rapid(at(0, 0, 0, 0, 0), {{"C", deg(30)}}, 9));
  CAM_ASSERT(r.ok());
  const Issue* is = first(r.value(), IssueKind::kCannotVerify);
  CAM_ASSERT(is != nullptr);
  CAM_EXPECT(is->line == 9);
  CAM_EXPECT(is->bodies.size() == 2 && is->bodies[1] == "stock");
  CAM_EXPECT(count(r.value(), IssueKind::kRapidIntoStock) == 0);
}

// A head-side rotary: B tilts the spindle about a pivot 200 mm up; the tool tip swings into a
// block on the table.
CAM_TEST(RotaryModel, HeadSideRotarySwingsTheToolIntoAFixture) {
  MachineDefinition m = tableTableMachine();
  Link base;
  base.name = "base";
  auto lin = [](const char* name, const char* parent, const char* addr, Vec3 axis, double lo, double hi) {
    Link l;
    l.name = name;
    l.parent = parent;
    l.address = addr;
    l.joint.type = JointType::kLinear;
    l.joint.axis = axis;
    l.joint.min = lo;
    l.joint.max = hi;
    l.joint.maxFeed = 5000;
    l.joint.rapidRate = 10000;
    return l;
  };
  Link swivel;
  swivel.name = "swivel";
  swivel.parent = "head";
  swivel.address = "B";
  swivel.joint.type = JointType::kRotary;
  swivel.joint.axis = {0, 1, 0};
  swivel.joint.origin = {0, 0, 200};
  swivel.joint.min = -45 * kDeg;
  swivel.joint.max = 45 * kDeg;
  swivel.joint.rapidRate = 2000 * kDeg;
  m.links = {base, lin("table", "base", "Y", {0, -1, 0}, -100, 100), lin("carriage", "base", "X", {1, 0, 0}, -150, 150),
             lin("head", "carriage", "Z", {0, 0, 1}, 0, 200), swivel};
  m.spindle.link = "swivel";
  m.workpieceLink = "table";
  m.kinematicType = KinematicType::kUnspecified;
  m.bodies = {m.bodies[2]};   // the nose
  m.bodies[0].link = "swivel";
  auto in = tableTableInput(m, true, false);
  in.fixtures = {boxFixture("block", {30, -5, 0}, {40, 5, 90})};
  auto mod = model(m, in);
  auto clear = mod.check(rapid({{"X", 0}, {"Y", 0}, {"Z", 0}, {"B", 0}}, {{"B", deg(10)}}));
  CAM_ASSERT(clear.ok());
  CAM_EXPECT(clear.value().swept && clear.value().issues.empty());
  if (!clear.value().issues.empty()) std::printf("%s", describe(clear.value()).c_str());
  auto r = mod.check(rapid({{"X", 0}, {"Y", 0}, {"Z", 0}, {"B", 0}}, {{"B", deg(-30)}}));
  CAM_ASSERT(r.ok());
  const Issue* is = first(r.value(), IssueKind::kFixtureContact);
  CAM_ASSERT(is != nullptr);
  CAM_EXPECT(is->bodies.size() == 2 && is->bodies[1] == "block");
  CAM_EXPECT(is->roles[0] == BodyRole::kFlutes || is->roles[0] == BodyRole::kShank || is->roles[0] == BodyRole::kHolder);
}

// RFC 0010 2.1 as a property: random bodies on every link of the table-table machine, random
// joint boxes and parameters; no point of the body moves more than sum rho_i |dq_i|.
CAM_TEST(RotarySweep, DisplacementBoundHoldsOnRandomMotions) {
  const MachineDefinition m = tableTableMachine();
  auto kin = KinematicModel::create(m).value();
  std::uint64_t s = 42;
  auto rnd = [&s](double lo, double hi) {
    s = s * 6364136223846793005ull + 1442695040888963407ull;
    return lo + (hi - lo) * (static_cast<double>(s >> 11) * 0x1p-53);
  };
  int checked = 0;
  for (int trial = 0; trial < 400; ++trial) {
    SweepBody b;
    const char* links[] = {"platter", "trunnion", "saddle", "head"};
    b.link = kin.linkIndex(links[trial % 4]);
    const Vec3 c{rnd(-120, 120), rnd(-120, 120), rnd(-80, 200)};
    const Vec3 h{rnd(0.1, 40), rnd(0.1, 40), rnd(0.1, 40)};
    b.localBox = Box3{c - h, c + h};
    b.local = rotationAbout({0, 0, 1}, {rnd(-10, 10), 0, 0}, rnd(-3, 3));
    JointValues q0 = at(rnd(-150, 150), rnd(-100, 100), rnd(0, 200), rnd(-30, 110), rnd(-720, 720));
    JointValues q1 = at(rnd(-150, 150), rnd(-100, 100), rnd(0, 200), rnd(-30, 110), rnd(-720, 720));
    JointValues lo, hi;
    for (const auto& [a, v] : q0) {
      lo[a] = std::min(v, q1[a]);
      hi[a] = std::max(v, q1[a]);
    }
    auto rho = displacementCoefficients(kin, b, lo, hi);
    CAM_ASSERT(rho.ok());
    const auto p0 = kin.linkPoses(q0).value()[static_cast<std::size_t>(b.link)];
    for (int k = 0; k < 8; ++k) {
      const double t = rnd(0, 1);
      JointValues qt;
      double bound = 0;
      for (std::size_t i = 0; i < kin.addresses().size(); ++i) {
        const std::string& a = kin.addresses()[i];
        qt[a] = q0[a] + (q1[a] - q0[a]) * t;
        bound += rho.value()[i] * std::fabs(qt[a] - q0[a]);
      }
      const auto pt = kin.linkPoses(qt).value()[static_cast<std::size_t>(b.link)];
      for (int corner = 0; corner < 9; ++corner) {
        const Box3& bx = b.localBox;
        const Vec3 x = corner == 8 ? Vec3{rnd(bx.min.x, bx.max.x), rnd(bx.min.y, bx.max.y), rnd(bx.min.z, bx.max.z)}
                                   : Vec3{corner & 1 ? bx.max.x : bx.min.x, corner & 2 ? bx.max.y : bx.min.y,
                                          corner & 4 ? bx.max.z : bx.min.z};
        const Vec3 home = b.local.toParent(x);
        const double moved = norm(pt.toParent(home) - p0.toParent(home));
        CAM_EXPECT(moved <= bound + 1e-9);
        ++checked;
      }
    }
  }
  CAM_EXPECT(checked == 400 * 8 * 9);
}

// rho on the table-table machine by hand: a point body at (50, 0, 30) on the platter.
CAM_TEST(RotarySweep, DisplacementCoefficientsByHand) {
  const MachineDefinition m = tableTableMachine();
  auto kin = KinematicModel::create(m).value();
  SweepBody b;
  b.link = kin.linkIndex("platter");
  b.localBox = Box3{{50, 0, 30}, {50, 0, 30}};
  JointValues z = at(0, 0, 0, 0, 0);
  auto rho = displacementCoefficients(kin, b, z, z).value();
  auto idx = [&](const char* a) {
    for (std::size_t i = 0; i < kin.addresses().size(); ++i)
      if (kin.addresses()[i] == a) return i;
    return std::size_t{99};
  };
  CAM_EXPECT_NEAR(rho[idx("C")], 50.0, 1e-6);                        // distance to the C axis
  CAM_EXPECT_NEAR(rho[idx("B")], std::sqrt(50.0 * 50 + 30 * 30), 1e-6);   // to the B axis, C fixed
  CAM_EXPECT_NEAR(rho[idx("Y")], 1.0, 1e-6);
  CAM_EXPECT(rho[idx("X")] == 0.0 && rho[idx("Z")] == 0.0);          // tool side
  // With C free over a full turn, rho_B covers every C angle: <= 30 + 50 (ball about the axis foot).
  JointValues lo = z, hi = z;
  lo["C"] = -4.0;
  hi["C"] = 4.0;
  auto rho2 = displacementCoefficients(kin, b, lo, hi).value();
  CAM_EXPECT(rho2[idx("B")] >= std::sqrt(50.0 * 50 + 30 * 30));
  CAM_EXPECT(rho2[idx("B")] <= 80.0 + 1e-6);
}

// The 3-axis Haas-style VMC through the same model: a rapid into the fixed jaw is a fixture
// contact (both rapid paths swept); a clear one is clear.
CAM_TEST(RotaryModel, ThreeAxisMachineThroughTheSameModel) {
  const auto s = cam::sim::machine::testing::viseSetup();
  RotaryModelInput in;
  in.machine = &s.machine.machine;
  in.fixtures = s.job.fixtures;
  in.partOnWorkpieceLink = Frame::translation({-350, -200, -400});   // G54, H = gauge length
  in.tool = s.job.tools[0].assembly;
  auto mod = model(s.machine.machine, in);
  // Machine coordinates (this VMC's table moves opposite to the program: joint = work offset + program).
  const JointValues above{{"X", -350 + 50}, {"Y", -200 - 10}, {"Z", -400 + 95 + 50}};
  auto r = mod.check(rapid(above, {{"Z", mm(-400 + 95 - 10)}}));
  CAM_ASSERT(r.ok());
  CAM_EXPECT(count(r.value(), IssueKind::kFixtureContact) >= 1);
  CAM_EXPECT(r.value().paths.size() == 1);
  auto clear = mod.check(rapid(above, {{"X", mm(-350 + 60)}, {"Z", mm(-400 + 95 + 40)}}));
  CAM_ASSERT(clear.ok());
  CAM_EXPECT(clear.value().swept && clear.value().issues.empty());
  CAM_EXPECT(clear.value().paths.size() == 2);
}

// 2.2 at the halving floor: a pass at a constant 1e-5 mm gap cannot be resolved (each sample is
// outside contact, the bound between samples is not): never clear, never a pass. A 0.05 mm gap
// is resolved as a measured near miss.
CAM_TEST(RotarySweep, UnresolvedAtTheFloorIsNeverClear) {
  const MachineDefinition m = tableTableMachine();
  auto kin = KinematicModel::create(m).value();
  for (double gap : {1e-5, 0.05}) {
    auto world = fclFactory()();
    auto boxMesh = [](Vec3 lo, Vec3 hi) {
      cam::sim::setup::Shape s;
      s.kind = cam::sim::setup::ShapeKind::kBox;
      s.box = Box3{lo, hi};
      return s;
    };
    CollisionGeometry ga, gb;
    ga.mesh = cam::sim::setup::tessellate(boxMesh({0, -50, 0}, {10, 50, 10})).value();
    gb.mesh = cam::sim::setup::tessellate(boxMesh({10 + gap, -5, 0}, {20, 5, 10})).value();
    std::vector<SweepBody> bodies(2);
    bodies[0].id = world->addBody("rail", ga, 1).value();
    bodies[0].link = kin.linkIndex("platter");
    bodies[0].localBox = Box3{{0, -50, 0}, {10, 50, 10}};
    bodies[0].group = 1;
    bodies[1].id = world->addBody("slider", gb, 2).value();
    bodies[1].link = kin.linkIndex("head");
    bodies[1].localBox = Box3{{10 + gap, -5, 0}, {20, 5, 10}};
    bodies[1].group = 2;
    SweepOptions so;
    so.contactClearance = 0.0;
    so.nearClearance = 0.5;
    auto r = sweepJointPath(kin, *world, bodies, {}, {JointLeg{at(0, -20, 0, 0, 0), at(0, 20, 0, 0, 0)}}, so);
    CAM_ASSERT(r.ok());
    CAM_ASSERT(r.value().findings.size() == 1);
    const auto& f = r.value().findings[0];
    if (gap < 1e-3) {
      CAM_EXPECT(f.outcome == SweepOutcome::kCannotVerify || f.outcome == SweepOutcome::kContact);
    } else {
      CAM_EXPECT(f.outcome == SweepOutcome::kNearMiss);
      CAM_EXPECT(f.measured);
      CAM_EXPECT_NEAR(f.distance, gap, 1e-5);
    }
  }
}

// Level 1 never changes a result: several index and turn motions, fast and reference paths.
CAM_TEST(RotaryModel, LevelOneMatchesReferencePath) {
  const MachineDefinition m = tableTableMachine();
  auto in = tableTableInput(m, true, true);
  in.fixtures.push_back(boxFixture("clamp", {40, -5, 0}, {50, 5, 120}));
  const std::vector<RotaryMotion> motions = {
      rapid(at(0, 0, 200, 0, 0), {{"B", deg(90)}}), rapid(at(0, 0, 0, 0, 0), {{"B", deg(-25)}}),
      rapid(at(0, 0, 60, 0, 0), {{"C", deg(270, true)}}), rapid(at(30, 20, 40, 45, 0), {{"B", deg(0)}}),
      rapid(at(0, 0, 0, 10, 0), {{"B", deg(100)}})};
  SimOptions fast, ref;
  ref.referencePath = true;
  SimStats fs;
  fast.stats = &fs;
  auto a = model(m, in, fast), b = model(m, in, ref);
  for (const auto& mo : motions) {
    auto ra = a.check(mo), rb = b.check(mo);
    CAM_ASSERT(ra.ok() && rb.ok());
    CAM_EXPECT(ra.value().swept == rb.value().swept);
    CAM_ASSERT(ra.value().issues.size() == rb.value().issues.size());
    for (std::size_t i = 0; i < ra.value().issues.size(); ++i) {
      const Issue& x = ra.value().issues[i];
      const Issue& y = rb.value().issues[i];
      CAM_EXPECT(x.kind == y.kind && x.message == y.message && x.bodies == y.bodies);
      CAM_EXPECT(x.distance == y.distance);
      CAM_EXPECT(x.axes.size() == y.axes.size());
      for (std::size_t k = 0; k < x.axes.size() && k < y.axes.size(); ++k) CAM_EXPECT(x.axes[k].value == y.axes[k].value);
    }
  }
  CAM_EXPECT(fs.rotaryLevel1Skipped > 0);
}

// A sample budget that is too small is "cannot verify", not a pass.
CAM_TEST(RotaryModel, SampleLimitIsCannotVerify) {
  const MachineDefinition m = tableTableMachine();
  SimOptions opt;
  opt.rotaryMaxSamples = 10;
  opt.referencePath = true;   // every step queried
  auto mod = model(m, tableTableInput(m, true, true), opt);
  auto r = mod.check(rapid(at(0, 0, 200, 0, 0), {{"B", deg(90)}}));
  CAM_ASSERT(r.ok());
  CAM_EXPECT(!r.value().swept);
  CAM_EXPECT(count(r.value(), IssueKind::kCannotVerify) == 1);
}
