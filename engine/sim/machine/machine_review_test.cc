// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
//
// Package V4: regression tests for review findings (review-fixes-v4): tool-change moves and
// positions the machine model must never pass as "verified" or abort on.
#include <cstdio>
#include <string>
#include <vector>

#include "engine/sim/machine/machine_sim.h"
#include "engine/sim/machine/test_setup.h"
#include "engine/testing/cam_test.h"

using namespace cam;
using namespace cam::sim::machine;
using namespace cam::sim::machine::testing;
namespace setup = cam::sim::setup;

namespace {

void addPost(setup::Setup& s, Box3 b) {
  setup::FixtureSpec f;
  f.name = "post";
  f.kind = setup::FixtureKind::kPlate;
  f.shape.kind = setup::ShapeKind::kBox;
  f.shape.box = b;
  s.job.fixtures.push_back(f);
}

MachineSimResult runIt(const setup::Setup& s, const std::vector<std::string>& lines, const SimOptions& o = {}) {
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

setup::ToolChangerSpec smallChanger() {
  setup::ToolChangerSpec tc;
  tc.pockets = 20;
  tc.centerIn = {-230, 0};
  tc.centerParked = {-500, 0};
  tc.diameter = 400;
  tc.undersideZ = -60;
  return tc;
}

}  // namespace

// Finding A: tool_change_xy "tool_change_position": the M06 X/Y move to the tool-change position
// was assigned, not swept. T3 (gauge 115) hangs to work Z285 at the tool-change Z; a post
// reaching Z300 sits on the diagonal from the cut (X50 Y30) to the tool-change XY (program X350
// Y200). T3 reaches the cut by an L path (clear), T5 (gauge 60, tip at Z340) returns along the
// diagonal (clear): only T3's M06 X/Y move with the old tool touches the post.
CAM_TEST(Review, R1_ToolChangeXYMoveIsNotSwept) {
  setup::Setup s = viseSetup();
  s.machine.profile.toolChangeXY = setup::ToolChangeXYSetting::kToolChangePosition;
  addPost(s, Box3{{190, 105, -100}, {210, 125, 300}});
  const std::vector<std::string> lines = {
      "O0001", "G90 G17 G40 G49 G80 G21",
      "T3 M06",                                   // line 4
      "G00 G90 G54 X350. Y30. S8000 M03",         // from TC (X350 Y200): along X350
      "X50.",                                     // along Y30
      "G43 H03 Z25. M08",
      "G01 Z-1. F500.",
      "G00 Z25.",
      "M05",
      "T5 M06",                                   // line 11: Z up at X50 Y30, then X/Y to TC with T3
      "G00 G90 G54 X50. Y30. S8000 M03",
      "G43 H05 Z25.",
      "G01 Z-1. F500.",
      "G00 Z25.",
      "M05",
      "M30"};
  const auto r = runIt(s, lines);
  std::printf("R1 (post on the M06 X/Y path):\n%s", describe(r).c_str());
  const Issue* hit = findIssue(r, IssueKind::kFixtureContact, 11);
  CAM_EXPECT(hit != nullptr);
  CAM_EXPECT(r.status == RunStatus::kIssuesFound);
  // Control: the post on T3's own (swept) L path is found on line 5 as before.
  setup::Setup c = viseSetup();
  c.machine.profile.toolChangeXY = setup::ToolChangeXYSetting::kToolChangePosition;
  addPost(c, Box3{{340, 105, -100}, {360, 125, 300}});
  const auto rc = runIt(c, lines);
  std::printf("R1 control (post on T3's swept L path):\n%s", describe(rc).c_str());
  CAM_EXPECT(rc.status == RunStatus::kIssuesFound);
  CAM_EXPECT(findIssue(rc, IssueKind::kFixtureContact, 5) != nullptr);
  // Without the post the program verifies: the X/Y leg is a swept rapid like any other.
  setup::Setup clear = viseSetup();
  clear.machine.profile.toolChangeXY = setup::ToolChangeXYSetting::kToolChangePosition;
  const auto rk = runIt(clear, lines);
  std::printf("R1 clear:\n%s", describe(rk).c_str());
  CAM_EXPECT(rk.status == RunStatus::kVerified);
}

// Finding A: two M06 in a row with tool_change_xy "unset" (X/Y unknown after the first): the
// second M06's moves start from an unknown X/Y. With the old tool at the tool-change height far
// above everything, vertical separation accepts them (stated); a tall post that reaches up to
// the old tool makes it "cannot verify", never verified.
CAM_TEST(Review, ToolChangeFromUnknownXY) {
  const std::vector<std::string> lines = {"O0001", "G90 G17 G40 G49 G80 G21", "T1 M06", "T3 M06",
                                          "G00 G90 G54 X50. Y30. S8000 M03", "G43 H03 Z25.", "M05", "M30"};
  setup::Setup s = viseSetup();
  s.machine.profile.toolChangeXY = setup::ToolChangeXYSetting::kUnset;
  const auto r = runIt(s, lines);
  std::printf("unknown XY:\n%s", describe(r).c_str());
  CAM_EXPECT(r.status == RunStatus::kVerified && findIssue(r, IssueKind::kCannotVerify, 5) == nullptr);
  setup::Setup t = s;
  addPost(t, Box3{{-200, -100, -100}, {-190, -90, 330}});   // far from the part, up to the old tool
  const auto rt = runIt(t, lines);
  std::printf("unknown XY, tall post:\n%s", describe(rt).c_str());
  CAM_EXPECT(rt.status != RunStatus::kVerified);
  CAM_EXPECT(findIssue(rt, IssueKind::kCannotVerify, 5) != nullptr);
}

// Finding B: Setting 49 "unset", M06 of the tool already in the spindle, machine with a
// tool_changer. Z became unknown (the change may or may not happen) before the carousel check,
// which posed the machine at Z NaN: Result::value() on an error (abort). The carousel is now
// checked where the axes stand if the change happens (Z at the tool-change position).
CAM_TEST(Review, R2_SameToolM06Setting49UnsetWithToolChanger) {
  setup::Setup s = viseSetup();
  s.machine.toolChanger = smallChanger();
  s.machine.profile.toolChangeXY = setup::ToolChangeXYSetting::kStay;
  s.machine.profile.skipSameToolChange = setup::OnOffSetting::kUnset;
  SimOptions o;
  o.initialPosition = Vec3{-300, -170, 0};
  const auto r = runIt(s, {"O0001", "G90 G17 G40 G49 G80 G21", "T1 M06", "G00 G90 G54 X50. Y30. S8000 M03",
                           "G43 H01 Z25.", "G00 Z50.", "M05", "T1 M06", "M30"},
                       o);
  std::printf("R2:\n%s", describe(r).c_str());
  // Both outcomes of the second M06 were checked (Z up and the carousel, or nothing moving) and
  // no motion follows while Z is unknown: verified is right; it must not abort.
  CAM_EXPECT(r.status == RunStatus::kVerified);
  // The same program with a stock that reaches the carousel: the carousel check ran (at Z of the
  // tool-change position) and reports on the second M06 (line 9) too.
  setup::Setup hi = s;
  hi.job.stock.max.z = 300.0;   // 300 mm tall block: up into the carousel
  const auto rh = runIt(hi, {"O0001", "G90 G17 G40 G49 G80 G21", "T1 M06", "G00 G90 G54 X50. Y30. S8000 M03",
                             "G43 H01 Z325.", "G00 Z350.", "M05", "T1 M06", "M30"},
                        o);
  std::printf("R2 tall stock:\n%s", describe(rh).c_str());
  bool second = false;
  for (const auto& is : rh.issues) second = second || (is.line == 9 && is.kind == IssueKind::kToolChangerContact);
  CAM_EXPECT(second);
}

// Finding B (audit): a G10 on a work offset the job does not give sets only X; a contact found
// on a motion in that offset placed the contact point through the NaN offset axes (posing the
// machine at NaN: abort). Now the work-coordinate contact point is simply unknown.
CAM_TEST(Review, ContactInPartlyKnownWorkOffsetDoesNotAbort) {
  setup::Setup s = viseSetup();
  const auto r = runIt(s, {"O0001", "G90 G17 G40 G49 G80 G21", "T1 M06", "G00 G90 G54 X-20. Y30. S8000 M03",
                           "G43 H01 Z25.", "G01 Z-5. F500.", "G10 L2 P2 X-300.", "G55 G00 X10.", "M30"});
  std::printf("G55 partly known:\n%s", describe(r).c_str());
  CAM_EXPECT(r.status == RunStatus::kIssuesFound);
  CAM_EXPECT(r.issues.empty() || r.issues[0].message.find("run failed") == std::string::npos);
}

// Finding J: travel was checked at the arc's chord vertices only, and an arc bulges past its
// chords by up to the chord deviation. With a 2 mm deviation a CCW half circle of radius 10
// (program X341 Y30 to X341 Y50 around X341 Y40) has chord vertices up to X349.66 (machine
// -0.34), while the arc reaches X351 (machine X+1, past the X maximum 0).
CAM_TEST(Review, ArcBulgePastTravelBetweenChords) {
  setup::Setup s = viseSetup();
  SimOptions o;
  o.maxChordDeviation = 2.0;
  const std::vector<std::string> lines = {"O0001", "G90 G17 G40 G49 G80 G21", "T1 M06",
                                          "G00 G90 G54 X341. Y30. S8000 M03", "G43 H01 Z25.", "G01 Z20. F500.",
                                          "G03 X341. Y50. I0. J10.", "G00 Z50.", "M05", "M30"};
  const auto r = runIt(s, lines, o);
  std::printf("arc bulge:\n%s", describe(r).c_str());
  const Issue* ot = findIssue(r, IssueKind::kAxisOverTravel, 8);
  CAM_ASSERT(ot != nullptr);
  CAM_EXPECT(ot->axis == "X");
  CAM_EXPECT_NEAR(ot->value, 1.0, 1e-9);
  // The same arc 2 mm further from the limit stays inside travel.
  std::vector<std::string> inside = lines;
  inside[3] = "G00 G90 G54 X339. Y30. S8000 M03";
  inside[6] = "G03 X339. Y50. I0. J10.";
  const auto ri = runIt(s, inside, o);
  CAM_EXPECT(findIssue(ri, IssueKind::kAxisOverTravel, 8) == nullptr);
}

// Finding K: a feed move from an unknown X/Y accepted by vertical separation returned before the
// spindle check: a G01 with the spindle stopped was not reported. After M06 with tool_change_xy
// "unset" X/Y are unknown; the G01 Z move (tip 100 mm above the stock) is clear by vertical
// separation but is a feed with the spindle stopped.
CAM_TEST(Review, FeedFromUnknownPositionChecksTheSpindle) {
  setup::Setup s = viseSetup();
  s.machine.profile.toolChangeXY = setup::ToolChangeXYSetting::kUnset;
  const auto r = runIt(s, {"O0001", "G90 G17 G40 G49 G80 G21", "T1 M06", "G01 G43 H01 Z100. F500.",
                           "G00 G90 G54 X50. Y30.", "M30"});
  std::printf("feed from unknown XY:\n%s", describe(r).c_str());
  CAM_EXPECT(findIssue(r, IssueKind::kSpindleOffFeed, 5) != nullptr);
  CAM_EXPECT(findIssue(r, IssueKind::kCannotVerify, 5) == nullptr);   // accepted by vertical separation
  CAM_EXPECT(r.status == RunStatus::kIssuesFound);
}
