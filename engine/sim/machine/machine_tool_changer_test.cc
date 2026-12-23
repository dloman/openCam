// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
// Umbrella tool changer at M06 (machine_sim.h "Tool changer") with the FCL CollisionWorld: a tall
// fixture under the carousel, a long tool hanging in it over a tall part, placeholders and the
// conservative bound, unknown X/Y, and the envelope geometry itself.
#include <cmath>
#include <cstdio>
#include <numbers>
#include <string>
#include <vector>

#include "engine/sim/machine/machine_sim.h"
#include "engine/sim/machine/test_setup.h"
#include "engine/sim/machine/tool_changer.h"
#include "engine/testing/cam_test.h"

using namespace cam;
using namespace cam::sim::machine;
using namespace cam::sim::machine::testing;
namespace setup = cam::sim::setup;

namespace {

// Geometry in the vise setup (machine_sim.h coordinates): the spindle axis is at base X0 Y0, the
// gauge line at the tool-change position at base Z0, part zero at base Z-400, and a work point
// p sits at base (p.x - X, p.y - Y) relative to the spindle when the program is at X, Y.
// Carousel: centre 230 mm to -X of the spindle when in, 500 mm when parked, diameter 400,
// underside 60 mm below the gauge line. Largest tool radius 31.75 (T1 holder), longest tool T3
// (gauge 115): envelope radius 231.75, zLow = min(-60, -115) = base Z-115 = work Z+285.
setup::Setup changerSetup() {
  setup::Setup s = viseSetup();
  setup::ToolChangerSpec tc;
  tc.pockets = 20;
  tc.centerIn = {-230, 0};
  tc.centerParked = {-500, 0};
  tc.diameter = 400;
  tc.undersideZ = -60;
  s.machine.toolChanger = tc;
  s.machine.profile.toolChangeXY = setup::ToolChangeXYSetting::kStay;
  s.machine.profile.skipSameToolChange = setup::OnOffSetting::kOff;
  return s;
}

// A post left of the vise (work X-300..-260, Y0..40) from Z-100 up to `top` (work Z). At the
// program's X50 Y30 it is at base X-350..-310, Y-30..10: under the carousel's slide path, far
// from the spindle tool.
void addPost(setup::Setup& s, double top) {
  setup::FixtureSpec f;
  f.name = "post";
  f.kind = setup::FixtureKind::kPlate;
  f.shape.kind = setup::ShapeKind::kBox;
  f.shape.box = Box3{{-300, 0, -100}, {-260, 40, top}};
  s.job.fixtures.push_back(f);
}

// Machine X-300 Y-170 Z0 = program X50 Y30 with G54 (-350, -200, -400).
SimOptions knownStart() {
  SimOptions o;
  o.initialPosition = Vec3{-300, -170, 0};
  return o;
}

// T1 M06 on line 4, a short cut, T5 M06 on line 10 at X50 Y30.
const std::vector<std::string> kProgram = {"O0002",          "G90 G17 G40 G49 G80 G21",   "(two tools)",
                                           "T1 M06",         "G00 G90 G54 X50. Y30. S8000 M03", "G43 H01 Z25. M08",
                                           "G01 Z-1. F500.", "G00 Z25.",                  "M05",
                                           "T5 M06",         "G00 G90 G54 X50. Y30. S8000 M03", "G43 H05 Z25.",
                                           "G00 Z50.",       "M05",                       "M30"};
constexpr int kFirstM06 = 5, kSecondM06 = 11;   // file lines ("%" is line 1)

MachineSimResult run(const setup::Setup& s, const SimOptions& o) {
  auto r = runText(s, program(kProgram), fclFactory(), o);
  if (!r.ok()) {
    MachineSimResult bad;
    Issue is;
    is.message = "run failed: " + r.error().message;
    bad.issues.push_back(is);
    return bad;
  }
  return r.value();
}

int countOn(const MachineSimResult& r, IssueKind kind, int line) {
  int n = 0;
  for (const auto& is : r.issues) n += is.kind == kind && is.line == line;
  return n;
}

}  // namespace

CAM_TEST(ToolChanger, EnvelopeContainsTheSweptDisc) {
  ChangerEnvelope e{{-500, 0}, {-230, 0}, 231.75, -115, 1000};
  auto m = envelopeMesh(e);
  CAM_ASSERT(m.ok());
  CAM_EXPECT(isStructurallyValid(m.value()));
  CAM_EXPECT(signedVolume(m.value()) > 0);   // outward oriented
  // At least the stadium's volume (area pi r^2 + 2 r d), at most the circumscribed polygons' hull.
  const double h = 1115, r = 231.75, d = 270;
  const double stadium = (std::numbers::pi * r * r + 2 * r * d) * h;
  CAM_EXPECT(signedVolume(m.value()) >= stadium);
  CAM_EXPECT(signedVolume(m.value()) <= stadium * 1.01);
  const Box3 b = bounds(m.value());
  CAM_EXPECT(b.min.x <= -500 - r && b.max.x >= -230 + r && b.min.y <= -r && b.max.y >= r);
  CAM_EXPECT_NEAR(b.min.z, -115, 1e-12);
  CAM_EXPECT(!envelopeMesh({{0, 0}, {0, 0}, 0, 0, 1}).ok());
  CAM_EXPECT(!envelopeMesh({{0, 0}, {0, 0}, 1, 1, 1}).ok());
  CAM_EXPECT(envelopeMesh({{0, 0}, {0, 0}, 1, 0, 1}).ok());   // no slide: one disc
  CAM_EXPECT_NEAR(boxDistance(Box3{{0, 0, 0}, {1, 1, 1}}, Box3{{4, 5, 1}, {6, 6, 2}}), 5.0, 1e-12);
  CAM_EXPECT(boxDistance(Box3{{0, 0, 0}, {1, 1, 1}}, Box3{{0.5, 0.5, 0.5}, {2, 2, 2}}) == 0.0);
}

CAM_TEST(ToolChanger, TallFixtureUnderTheCarouselIsReportedOnItsM06Line) {
  setup::Setup s = changerSetup();
  addPost(s, 300);   // base Z-100: 15 mm above the lowest hanging tool tip
  const auto r = run(s, knownStart());
  const Issue* first = findIssue(r, IssueKind::kToolChangerContact, kFirstM06);
  const Issue* second = findIssue(r, IssueKind::kToolChangerContact, kSecondM06);
  if (!first || !second) std::printf("%s", describe(r).c_str());
  CAM_ASSERT(first && second);
  CAM_EXPECT(first->severity == Severity::kError);
  CAM_EXPECT(first->bodies.size() == 2 && first->bodies[0] == "tool changer" && first->bodies[1] == "post");
  CAM_EXPECT(first->roles[1] == BodyRole::kFixture);
  CAM_EXPECT(first->hasContactPoint);
  CAM_EXPECT(r.status == RunStatus::kIssuesFound);
  // Nothing else is wrong with the program.
  for (const auto& is : r.issues) CAM_EXPECT(is.kind == IssueKind::kToolChangerContact);
  // Fast and reference paths agree.
  SimOptions ref = knownStart();
  ref.referencePath = true;
  const auto rr = run(s, ref);
  CAM_EXPECT(describe(rr) == describe(r));
}

CAM_TEST(ToolChanger, ShortFixtureVerifies) {
  setup::Setup s = changerSetup();
  addPost(s, 250);   // base Z-150: 35 mm below the envelope
  const auto r = run(s, knownStart());
  if (r.status != RunStatus::kVerified) std::printf("%s", describe(r).c_str());
  CAM_EXPECT(r.status == RunStatus::kVerified);
  CAM_EXPECT(r.issues.empty());
  // Without known X/Y at the first M06 the bound decides it the same way (35 mm > 2 mm).
  const auto u = run(s, {});
  CAM_EXPECT(countOn(u, IssueKind::kCannotVerify, kFirstM06) == 0);
}

CAM_TEST(ToolChanger, WithinClearanceIsANearMiss) {
  setup::Setup s = changerSetup();
  addPost(s, 284);   // 1 mm below zLow
  const auto r = run(s, knownStart());
  CAM_EXPECT(countOn(r, IssueKind::kNearMiss, kFirstM06) == 1);
  CAM_EXPECT(countOn(r, IssueKind::kToolChangerContact, kFirstM06) == 0);
}

CAM_TEST(ToolChanger, LongToolInTheCarouselHitsATallPart) {
  setup::Setup s = changerSetup();
  s.job.workOffsets = {{"G54", {-350, -200, -250}}};   // part top at base Z-250
  {
    const auto r = run(s, knownStart());
    if (r.status != RunStatus::kVerified) std::printf("%s", describe(r).c_str());
    CAM_EXPECT(r.status == RunStatus::kVerified);   // T3 (115) hangs to Z-115
  }
  // T9, never called, gauge length 300: hangs in the carousel down to base Z-300.
  Tool t9 = s.job.tools.front();
  t9.number = 9;
  t9.id = ToolId{"t9"};
  t9.assembly.cutter.overallLength = 300;
  t9.assembly.stickOut = 200;
  t9.assembly.gaugeLength = 300;
  s.job.tools.push_back(t9);
  const auto r = run(s, knownStart());
  bool stockHit = false;
  for (const auto& is : r.issues)
    if (is.kind == IssueKind::kToolChangerContact && is.line == kFirstM06 && is.bodies.size() == 2 && is.bodies[1] == "stock")
      stockHit = is.roles[1] == BodyRole::kStock && is.message.find("T9") != std::string::npos;
  if (!stockHit) std::printf("%s", describe(r).c_str());
  CAM_EXPECT(stockHit);
}

// The whole TOOL OFFSET page in the job file: an H register no job tool uses is a tool left in
// the carousel. Its length is L = H - S (S = 0 here, kind tool_length); its radius is unknown, so
// every M06 falls back to the height bound. An H of 0 is an empty row.
CAM_TEST(ToolChanger, OffsetOnlyToolCountsByLengthAndUsesTheBound) {
  {
    // H7 = 300 (no T7 in the job): hangs to base Z-300, so the short post (Z-150) is not
    // provably far: cannot verify on both M06 lines, never a contact (no radius, no envelope).
    setup::Setup s = changerSetup();
    s.job.lengthOffsets[7] = {300, 0};
    addPost(s, 250);
    const auto r = run(s, knownStart());
    CAM_EXPECT(countOn(r, IssueKind::kCannotVerify, kFirstM06) == 1);
    CAM_EXPECT(countOn(r, IssueKind::kCannotVerify, kSecondM06) == 1);
    CAM_EXPECT(countOn(r, IssueKind::kToolChangerContact, kFirstM06) == 0);
    bool named = false;
    for (const auto& is : r.issues)
      named |= is.line == kFirstM06 && is.message.find("known only by its H") != std::string::npos;
    if (!named) std::printf("%s", describe(r).c_str());
    CAM_EXPECT(named);
  }
  {
    // H7 = 100, shorter than T3 (115): the bound is zLow = min(-60, -115); the post is far.
    setup::Setup s = changerSetup();
    s.job.lengthOffsets[7] = {90, 10};
    addPost(s, 250);
    const auto r = run(s, knownStart());
    if (r.status != RunStatus::kVerified) std::printf("%s", describe(r).c_str());
    CAM_EXPECT(r.status == RunStatus::kVerified);
    bool stated = false;
    for (const auto& a : r.assumptions) stated |= a.find("1 other tool(s) whose H is in the job file") != std::string::npos;
    CAM_EXPECT(stated);
  }
  {
    // An empty row (H = 0) is not a tool: the exact envelope check still runs and finds the post.
    setup::Setup s = changerSetup();
    s.job.lengthOffsets[7] = {0, 0};
    addPost(s, 300);
    CAM_EXPECT(countOn(run(s, knownStart()), IssueKind::kToolChangerContact, kFirstM06) == 1);
  }
}

CAM_TEST(ToolChanger, PlaceholdersAreCannotVerifyUnlessProvablyFar) {
  for (const char* field : {"tool_changer.diameter", "tool_changer.center_in", "tool_changer"}) {
    setup::Setup s = changerSetup();
    s.machine.placeholders = {{field, "not measured"}};
    addPost(s, 300);
    const auto r = run(s, knownStart());
    CAM_EXPECT(countOn(r, IssueKind::kCannotVerify, kFirstM06) == 1);
    CAM_EXPECT(countOn(r, IssueKind::kCannotVerify, kSecondM06) == 1);
    CAM_EXPECT(countOn(r, IssueKind::kToolChangerContact, kFirstM06) == 0);   // placeholder values unused
  }
  {
    // Underside known, X/Y placeholder: zLow = min(-60, -115); the short post (Z-150) is far.
    setup::Setup s = changerSetup();
    s.machine.placeholders = {{"tool_changer.center_parked", "not measured"}};
    addPost(s, 250);
    const auto r = run(s, knownStart());
    CAM_EXPECT(countOn(r, IssueKind::kCannotVerify, kFirstM06) == 0);
    CAM_EXPECT(countOn(r, IssueKind::kCannotVerify, kSecondM06) == 0);
    CAM_EXPECT(r.status == RunStatus::kCannotVerify);   // the placeholder itself (setup issue)
  }
  {
    // Underside a placeholder: zLow = -115 - 50 = -165, so the post at Z-150 is not provably far,
    // while one at Z-200 is.
    setup::Setup s = changerSetup();
    s.machine.placeholders = {{"tool_changer.underside_z", "not measured"}};
    addPost(s, 250);
    CAM_EXPECT(countOn(run(s, knownStart()), IssueKind::kCannotVerify, kFirstM06) == 1);
    s.job.fixtures.back().shape.box.max.z = 200;
    CAM_EXPECT(countOn(run(s, knownStart()), IssueKind::kCannotVerify, kFirstM06) == 0);
  }
}

CAM_TEST(ToolChanger, UnknownXYUsesTheBound) {
  setup::Setup s = changerSetup();
  addPost(s, 300);
  const auto r = run(s, {});   // first M06 from an unknown position
  CAM_EXPECT(countOn(r, IssueKind::kCannotVerify, kFirstM06) == 1);
  CAM_EXPECT(countOn(r, IssueKind::kToolChangerContact, kSecondM06) == 1);   // X/Y known by then
}

CAM_TEST(ToolChanger, AbsentIsNotChecked) {
  setup::Setup s = changerSetup();
  s.machine.toolChanger.reset();
  addPost(s, 300);
  const auto r = run(s, knownStart());
  CAM_EXPECT(r.status == RunStatus::kVerified);
  bool stated = false;
  for (const auto& a : r.assumptions) stated = stated || a.find("no tool_changer") != std::string::npos;
  CAM_EXPECT(stated);
}
