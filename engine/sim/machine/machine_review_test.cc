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
