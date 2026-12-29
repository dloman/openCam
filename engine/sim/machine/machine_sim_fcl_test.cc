// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
// Machine simulation (package V4) with the FCL CollisionWorld: contacts with the stock mesh
// exported from the height map (holder, shank, rapid into stock), no false contacts after the
// material was cut, tapered holders, and real drill points. Also defines testing::fclFactory().
#include <cstdio>
#include <memory>
#include <optional>

#include "engine/adapters/fcl/fcl_collision_world.h"
#include "engine/sim/machine/machine_sim.h"
#include "engine/sim/machine/test_setup.h"
#include "engine/testing/cam_test.h"

namespace cam::sim::machine::testing {
CollisionWorldFactory fclFactory() {
  return [] { return adapters::makeFclCollisionWorld(); };
}
}  // namespace cam::sim::machine::testing

using namespace cam;
using namespace cam::sim::machine;
using namespace cam::sim::machine::testing;
namespace setup = cam::sim::setup;

namespace {
const std::vector<std::string> kHeader = {"O0002", "G90 G17 G40 G49 G80 G21"};  // lines 2, 3

MachineSimResult run(const std::vector<std::string>& body, const setup::Setup& s = viseSetup(),
                     const SimOptions& o = {}) {
  std::vector<std::string> lines = kHeader;
  lines.insert(lines.end(), body.begin(), body.end());
  auto r = runText(s, program(lines), fclFactory(), o);
  if (!r.ok()) {
    MachineSimResult bad;
    Issue is;
    is.message = "run failed: " + r.error().message;
    bad.issues.push_back(is);
    return bad;
  }
  return r.value();
}

Tool* findTool(setup::Setup& s, int n) {
  for (auto& t : s.job.tools)
    if (t.number == n) return &t;
  return nullptr;
}

bool hasError(const MachineSimResult& r) {
  for (const auto& is : r.issues)
    if (is.severity != Severity::kWarning) return true;
  return false;
}
}  // namespace

CAM_TEST(MachineSimFcl, SlotThenRapidBackIntoItIsClean) {
  // Cut a full-width slot at Z-5, retract, rapid back down into the slot: the stock mesh must
  // follow the cut, so neither the retract nor the rapid into the slot is a stock contact.
  const auto r = run({"T1 M06", "G00 G90 G54 X-10. Y30. S8000 M03", "G43 H01 Z25. M08", "G00 Z-5.",
                      "G01 X110. F500.", "G00 Z25.", "G00 X50.", "G00 Z-4.", "G00 Z25.", "M30"});
  CAM_EXPECT(!hasError(r));
  CAM_EXPECT(r.status == RunStatus::kVerified);
  CAM_EXPECT(r.simulatedMotions == r.interpretedMotions);
  if (hasError(r)) std::printf("%s", describe(r).c_str());
}

CAM_TEST(MachineSimFcl, RapidIntoStock) {
  const auto r = run({"T1 M06", "G00 G90 G54 X50. Y30. S8000 M03", "G43 H01 Z25. M08", "G00 Z-3.", "G00 Z25.", "M30"});
  const Issue* is = findIssue(r, IssueKind::kRapidIntoStock, 7);
  CAM_ASSERT(is != nullptr);
  CAM_EXPECT(is->bodies[0] == "flutes" && is->bodies[1] == "stock");
  CAM_EXPECT(!is->stockSnapshot.empty());
  CAM_EXPECT(r.status == RunStatus::kIssuesFound);
  for (const auto& x : r.issues) CAM_EXPECT(x.line >= 7);
}

CAM_TEST(MachineSimFcl, ShankWiderThanCutRubsTheWall) {
  auto s = viseSetup();
  findTool(s, 5)->assembly.cutter.shankDiameter = 12.0;   // flutes 15, shank 15..20 above tip
  const auto r = run({"T5 M06", "G00 G90 G54 X50. Y30. S8000 M03", "G43 H05 Z25. M08", "G00 Z2.",
                      "G01 Z-18. F200.", "G00 Z25.", "M30"},
                     s);
  const Issue* is = findIssue(r, IssueKind::kShankContact, 8);
  CAM_ASSERT(is != nullptr);
  CAM_EXPECT(is->bodies[0] == "shank");
  for (const auto& x : r.issues) CAM_EXPECT(x.severity == Severity::kWarning || x.line >= 8);
}

CAM_TEST(MachineSimFcl, TaperedHolderInDeepHole) {
  auto s = viseSetup();
  // Tapered holder reaching 20 mm above the tip with radius 8 (> the 5 mm hole).
  findTool(s, 5)->assembly.holder.profile = {{25, 0}, {8, 40}};
  const auto r = run({"T5 M06", "G00 G90 G54 X50. Y30. S8000 M03", "G43 H05 Z25. M08", "G00 Z2.",
                      "G01 Z-22. F200.", "G00 Z25.", "M30"},
                     s);
  const Issue* is = findIssue(r, IssueKind::kHolderContact, 8);
  if (is == nullptr) std::printf("%s", describe(r).c_str());
  CAM_ASSERT(is != nullptr);
  CAM_EXPECT(is->bodies[0] == "holder" && is->bodies[1] == "stock");
  // Contact where the holder tip (20 above the cutter tip) reaches the stock top Z0, within
  // the tessellation oversize and contact tolerance.
  CAM_EXPECT_NEAR(is->axes[2].value, -400 + 60 - 20, 0.1);
  // Same plunge, 2 mm shallower than the holder reach: clean.
  const auto ok = run({"T5 M06", "G00 G90 G54 X50. Y30. S8000 M03", "G43 H05 Z25. M08", "G00 Z2.",
                       "G01 Z-18. F200.", "G00 Z25.", "M30"},
                      s);
  CAM_EXPECT(!hasError(ok));
}

CAM_TEST(MachineSimFcl, DrillCycleWithPointedDrill) {
  auto s = viseSetup();
  Tool* d = findTool(s, 3);
  d->assembly.cutter.shape = CutterShape::kDrill;
  d->assembly.cutter.tipAngle = 118.0 * 3.14159265358979323846 / 180.0;
  const auto r = run({"T3 M06", "G00 G90 G54 X50. Y30. S2000 M03", "G43 H03 Z25. M08", "G83 Z-15. R2. Q5. F150.",
                      "X20.", "G80", "G00 Z25.", "M30"},
                     s);
  CAM_EXPECT(!hasError(r));
  CAM_EXPECT(r.simulatedMotions == r.interpretedMotions);
  if (hasError(r)) std::printf("%s", describe(r).c_str());
  // Through the stock into the vise base (top Z-30): fixture contact on the cycle line.
  const auto bad = run({"T3 M06", "G00 G90 G54 X50. Y30. S2000 M03", "G43 H03 Z25. M08", "G83 Z-35. R2. Q5. F150.",
                        "G80", "G00 Z25.", "M30"},
                       s);
  const Issue* is = findIssue(bad, IssueKind::kFixtureContact, 7);
  CAM_ASSERT(is != nullptr);
  CAM_EXPECT(is->bodies[1] == "vise base");
}

CAM_TEST(MachineSimFcl, FakeAndFclAgreeOnFixtureContacts) {
  const std::vector<std::string> body = {"T1 M06", "G00 G90 G54 X-40. Y-10. S8000 M03", "G43 H01 Z25. M08",
                                         "G00 Z-8.", "G00 X-20.", "G00 Z25.", "M30"};
  std::vector<std::string> lines = kHeader;
  lines.insert(lines.end(), body.begin(), body.end());
  auto a = runText(viseSetup(), program(lines), fakeFactory());
  auto b = runText(viseSetup(), program(lines), fclFactory());
  CAM_ASSERT(a.ok() && b.ok());
  const Issue* fa = findIssue(a.value(), IssueKind::kFixtureContact, 8);
  const Issue* fb = findIssue(b.value(), IssueKind::kFixtureContact, 8);
  CAM_ASSERT(fa != nullptr && fb != nullptr);
  CAM_EXPECT_NEAR(fa->axes[0].value, fb->axes[0].value, 0.02);
}

// Positioning feed (shop_rules.positioning_feed): the shop's post writes multi-axis rapids as
// G1 at a high feed. At or above that feed the flutes entering stock are a rapid into stock
// (message "positioning feed"), on the line of the move; below it the same move is a cut.
namespace {
setup::Setup positioningSetup(std::optional<double> feed = 3000.0) {
  auto s = viseSetup();
  s.machine.shopRules.positioningFeed = feed;
  return s;
}
// T1 above the stock at X-20 Y30, then a G1 X120 at Z`z` through (or over) the 20 mm stock
// (top at Z0) at feed `f`; the move is on line 8.
std::vector<std::string> positioningBody(const std::string& z, const std::string& f) {
  return {"T1 M06", "G00 G90 G54 X-20. Y30. S8000 M03", "G43 H01 Z25. M08", "G00 Z" + z,
          "G01 X120. Z" + z + " F" + f, "G00 Z25.", "M30"};
}
}  // namespace

CAM_TEST(MachineSimFcl, PositioningFeedThroughStockIsARapidIntoStock) {
  const auto r = run(positioningBody("-2.", "3000."), positioningSetup());
  const Issue* is = findIssue(r, IssueKind::kRapidIntoStock, 8);
  CAM_ASSERT(is != nullptr);
  CAM_EXPECT(is->bodies[0] == "flutes" && is->bodies[1] == "stock");
  CAM_EXPECT(is->message.find("positioning feed") != std::string::npos);
  CAM_EXPECT(r.status == RunStatus::kIssuesFound);
  for (const auto& x : r.issues) CAM_EXPECT(x.line >= 8);
  // The path is the programmed straight line (no dog-leg alternates).
  bool found = false;
  for (const auto& p : r.sweptPaths)
    if (p.line == 8) {
      found = true;
      CAM_EXPECT(p.kind == PathKind::kFeed && p.alternates.empty() && p.joints.size() == 2);
    }
  CAM_EXPECT(found);
  // Above the positioning feed too, and exactly at it.
  CAM_EXPECT(findIssue(run(positioningBody("-2.", "5000."), positioningSetup()), IssueKind::kRapidIntoStock, 8));
  CAM_EXPECT(findIssue(run(positioningBody("-2.", "2999.99"), positioningSetup(2999.99)), IssueKind::kRapidIntoStock, 8));
}

CAM_TEST(MachineSimFcl, BelowPositioningFeedOrUnsetIsACut) {
  for (const auto& s : {positioningSetup(), positioningSetup(std::nullopt)}) {
    const auto r = run(positioningBody("-2.", s.machine.shopRules.positioningFeed ? "2999." : "3000."), s);
    CAM_EXPECT(!hasError(r));
    CAM_EXPECT(r.status == RunStatus::kVerified);
    if (hasError(r)) std::printf("%s", describe(r).c_str());
  }
}

CAM_TEST(MachineSimFcl, PositioningFeedAboveTheStockVerifies) {
  const auto r = run(positioningBody("5.", "3000."), positioningSetup());
  CAM_EXPECT(!hasError(r));
  CAM_EXPECT(r.status == RunStatus::kVerified);
  if (hasError(r)) std::printf("%s", describe(r).c_str());
}

CAM_TEST(MachineSimFcl, PositioningFeedArcIntoStockAndCycleFeedsAreCuts) {
  // An arc at the positioning feed dipping into the stock is reported too.
  const auto arc = run({"T1 M06", "G00 G90 G54 X-10. Y30. S8000 M03", "G43 H01 Z25. M08", "G00 Z-2.",
                        "G03 X30. Y30. I20. J0. F3000.", "G00 Z25.", "M30"},
                       positioningSetup());
  CAM_EXPECT(findIssue(arc, IssueKind::kRapidIntoStock, 8) != nullptr);
  // A canned-cycle feed is a cut whatever its value (a rigid-tap feed is pitch x rpm).
  const auto cycle = run({"T1 M06", "G00 G90 G54 X50. Y30. S8000 M03", "G43 H01 Z25. M08",
                          "G98 G81 X50. Y30. Z-5. R2. F3000.", "G80", "G00 Z25.", "M30"},
                         positioningSetup());
  CAM_EXPECT(!hasError(cycle));
  if (hasError(cycle)) std::printf("%s", describe(cycle).c_str());
}

CAM_TEST(MachineSimFcl, ArcChordsLeaveTheMaterialInsideTheRealArc) {
  // V20 prerequisite: arcs are cut into the height map as chords, and the tool on a chord reaches
  // further toward the arc's centre than the real tool (up to the chord deviation). The chords
  // are now cut with the tool reduced by a proven bound on their distance from the arc, so the
  // island left inside the arc keeps its real radius. With a coarse chord deviation (0.2 mm, so
  // the effect is visible at a 0.25 mm cell): T1 (r 5) runs a full circle of radius 10 and one
  // of radius 12 around (50, 30) at Z-2, leaving an island of radius 5 up to Z0. A rapid at Z-1
  // whose cutter edge comes 4.85 mm from the centre (0.15 mm into the island) at the middle of
  // the first chord is a rapid into stock. Before the fix the first chord had cut the island
  // back to 4.81 mm there and the rapid was verified. (V4's own sweep does not see a 0.15 mm
  // contact: it is below the stock resolution, docs/hsim/stock-resolution.md; V2's check on the
  // height map does.)
  SimOptions o;
  o.maxChordDeviation = 0.2;
  const auto r = run({"T1 M06", "G00 G90 G54 X60. Y30. S8000 M03", "G43 H01 Z25. M08", "G01 Z-2. F300.",
                      "G02 X60. Y30. I-10. J0. F800.", "G01 X62.", "G02 X62. Y30. I-12. J0.", "G00 Z5.",
                      "G00 X59.0755 Y25.136", "G01 Z-1. F300.", "G00 X60.246 Y31.0207", "G00 Z25.", "M30"},
                     viseSetup(), o);
  CAM_EXPECT(findIssue(r, IssueKind::kHeightMapRapidIntoStock, 14) != nullptr);
  CAM_EXPECT(r.status == RunStatus::kIssuesFound);
  for (const auto& is : r.issues)
    if (is.severity != Severity::kWarning) CAM_EXPECT(is.line == 14);
  if (findIssue(r, IssueKind::kHeightMapRapidIntoStock, 14) == nullptr) std::printf("%s", describe(r).c_str());
}

CAM_TEST(MachineSimFcl, KnownLimitShankRubBelowTheStockResolution) {
  // Documents a limit (docs/hsim/stock-resolution.md), not wanted behaviour. T5 (flutes r 5)
  // with 2 mm flutes and a wider shank runs along a slot at Y4.88, Z-4, so the shank (z -2 up)
  // rubs the slot's +Y wall (y = 9.88) over 2 mm of height, by (shank r - 5) mm. Cell centres
  // (0.25 mm cells from the stock corner) at y = 9.875 (cut) and 10.125 (kept, its square
  // starting at y = 10): V4's eroded shank (radius - 0.1868) reaches that square only when the
  // rub exceeds 10 - 9.88 + 0.1868 = 0.3068 mm. A 0.25 mm rub is a real contact that is not
  // reported; 0.35 mm is. (No V2 check covers the shank.) The worst case of this kind is
  // h / 2 + h sqrt(2) / 2 + stockContactTolerance = 0.31 mm at h = 0.25.
  auto rub = [](double shankR) {
    auto s = viseSetup();
    auto& a = findTool(s, 5)->assembly;
    a.cutter.fluteLength = 2.0;
    a.cutter.shankDiameter = 2.0 * shankR;
    // T1 (r 5) cuts the slot first, so the shank meets no stock face ahead of it, only the wall.
    return run({"T1 M06", "G00 G90 G54 X-10. Y4.88 S8000 M03", "G43 H01 Z25. M08", "G00 Z-4.", "G01 X110. F500.",
                "G00 Z25.", "T5 M06", "G00 G90 G54 X-10. Y4.88 S8000 M03", "G43 H05 Z25. M08", "G00 Z-4.",
                "G01 X110. F500.", "G00 Z25.", "M30"},
               s);
  };
  auto shank = [](const MachineSimResult& r) {
    for (const auto& is : r.issues)
      if (is.kind == IssueKind::kShankContact) return true;
    return false;
  };
  const auto r25 = rub(5.25), r35 = rub(5.35);
  CAM_EXPECT(!shank(r25));   // KNOWN LIMIT: a real 0.25 mm rub, not seen at a 0.25 mm cell
  CAM_EXPECT(shank(r35));
  if (shank(r25) || !shank(r35)) std::printf("%s\n%s", describe(r25).c_str(), describe(r35).c_str());
}
