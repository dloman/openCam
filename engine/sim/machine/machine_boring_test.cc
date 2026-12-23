// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
// Machine simulation (package V4) of a boring bar (job boring_bars, machine_sim.h "Boring
// bars"): T1 of the vise setup (10 mm, flutes 22) declared a boring bar with a 6 mm bar and a
// 3 x 3 mm insert reaching 5 mm. Setting 27 of the test machine shifts X-. With the FCL
// CollisionWorld (the bore exists only in the stock mesh). Every program is also run on the
// reference path (no fast paths) and must give the identical result.
#include <cstdio>
#include <optional>
#include <string>
#include <vector>

#include "engine/adapters/fcl/fcl_collision_world.h"
#include "engine/sim/machine/machine_sim.h"
#include "engine/sim/machine/result_dump.h"
#include "engine/sim/machine/test_setup.h"
#include "engine/testing/cam_test.h"
#include "engine/types/units.h"

using namespace cam;
using namespace cam::sim::machine;
using namespace cam::sim::machine::testing;
namespace setup = cam::sim::setup;

namespace {

// Lines 2..6; the program body starts on line 7.
const std::vector<std::string> kHeader = {"O0003", "G90 G17 G40 G49 G80 G21", "T1 M06",
                                          "G00 G90 G54 X50. Y30. S800 M03", "G43 H01 Z25. M08"};

// T1 as a boring bar; `directionDeg` nullopt = "unset".
setup::Setup boringSetup(std::optional<double> directionDeg) {
  setup::Setup s = viseSetup();
  setup::BoringBarSpec b;
  b.tool = 1;
  b.barDiameter = 6.0;
  b.insertReach = 5.0;
  b.insertWidth = 3.0;
  b.insertHeight = 3.0;
  if (directionDeg) b.insertDirection = degToRad(*directionDeg);
  s.job.boringBars = {b};
  return s;
}

CollisionWorldFactory fcl(bool fast) {
  return [fast] { return adapters::makeFclCollisionWorld(adapters::FclOptions{.fastPaths = fast}); };
}

// Runs the program on the fast path, and checks the reference path gives the same result.
MachineSimResult run(const std::vector<std::string>& body, const setup::Setup& s) {
  std::vector<std::string> lines = kHeader;
  lines.insert(lines.end(), body.begin(), body.end());
  const std::string text = program(lines);
  SimOptions o;
  auto fast = runText(s, text, fcl(true), o);
  o.referencePath = true;
  auto ref = runText(s, text, fcl(false), o);
  CAM_EXPECT(fast.ok() && ref.ok());
  if (!fast.ok() || !ref.ok()) return {};
  const bool same = dumpResult(fast.value()) == dumpResult(ref.value());
  CAM_EXPECT(same);
  if (!same) std::printf("fast and reference results differ for:\n%s\n", text.c_str());
  return fast.value();
}

bool hasError(const MachineSimResult& r) {
  for (const auto& is : r.issues)
    if (is.severity == Severity::kError) return true;
  return false;
}

void expectVerified(const MachineSimResult& r, int line) {
  if (r.status != RunStatus::kVerified) {
    ::cam::testing::reportFailure(__FILE__, line, "expected verified, got:\n" + describe(r));
  }
}

const char* kG76 = "G98 G76 Z-10. R2. Q0.5 F50.";   // line 7
}  // namespace

CAM_TEST(MachineBoring, G76ShiftAwayFromTheWallVerifies) {
  // Insert pointing +X, Setting 27 shifts X-: the 0.5 mm shift takes the insert off the wall.
  const auto r = run({kG76, "G80", "M30"}, boringSetup(0.0));
  expectVerified(r, __LINE__);
  CAM_EXPECT(r.simulatedMotions == r.interpretedMotions);
  // The same program with T1 an ordinary 10 mm end mill is the old false alarm: the round
  // cutter's far side goes into the wall on the shift.
  const auto round = run({kG76, "G80", "M30"}, viseSetup());
  CAM_EXPECT(findIssue(round, IssueKind::kRapidIntoStock, 7) != nullptr);
}

CAM_TEST(MachineBoring, G76ShiftIntoTheWallByTheBar) {
  // The bar (radius 3) shifted 2.5 mm reaches 5.5 mm, past the 5 mm bore wall.
  const auto r = run({"G98 G76 Z-10. R2. Q2.5 F50.", "G80", "M30"}, boringSetup(0.0));
  const Issue* is = findIssue(r, IssueKind::kRapidIntoStock, 7);
  CAM_ASSERT(is != nullptr);
  CAM_EXPECT(is->bodies.size() == 2 && is->bodies[0] == "boring bar" && is->bodies[1] == "stock");
  CAM_EXPECT(is->roles.size() == 2 && is->roles[0] == BodyRole::kFlutes);
  CAM_EXPECT(r.status == RunStatus::kIssuesFound);
  // 1.5 mm still leaves the bar inside the bore (4.5 mm < 5 mm).
  expectVerified(run({"G98 G76 Z-10. R2. Q1.5 F50.", "G80", "M30"}, boringSetup(0.0)), __LINE__);
}

CAM_TEST(MachineBoring, G76WithTheInsertPointingTheWayItShifts) {
  // Insert pointing -X: the 0.5 mm shift drives it into the wall.
  const auto r = run({kG76, "G80", "M30"}, boringSetup(180.0));
  const Issue* is = findIssue(r, IssueKind::kRapidIntoStock, 7);
  CAM_ASSERT(is != nullptr);
  CAM_EXPECT(is->bodies[0] == "insert" && is->bodies[1] == "stock");
  CAM_EXPECT(r.status == RunStatus::kIssuesFound);
}

CAM_TEST(MachineBoring, UnknownInsertDirectionCannotVerifyOnlyWhereItMatters) {
  // "unset": the G76 shift needs the direction, so the cycle line is cannot verify (no error,
  // no pass).
  const auto r = run({kG76, "G80", "M30"}, boringSetup(std::nullopt));
  CAM_EXPECT(r.status == RunStatus::kCannotVerify);
  CAM_EXPECT(!hasError(r));
  const Issue* is = findIssue(r, IssueKind::kCannotVerify, 7);
  CAM_ASSERT(is != nullptr);
  CAM_EXPECT(is->message.find("insert_direction_deg") != std::string::npos);
  // A bore that never stops the spindle in the hole does not need it.
  expectVerified(run({"G98 G85 Z-10. R2. F50.", "G80", "M30"}, boringSetup(std::nullopt)), __LINE__);
  // Nor does a spindle stop above the part (the circle touches nothing).
  expectVerified(run({"G98 G85 Z-10. R2. F50.", "G80", "M05", "G00 X60.", "M30"}, boringSetup(std::nullopt)),
                 __LINE__);
}

CAM_TEST(MachineBoring, M19ManualShiftAndRetract) {
  // Bore, orient, shift off the wall by hand, retract.
  const std::vector<std::string> away = {"G01 Z-10. F50.", "M19", "G00 X49.5", "G00 Z25.", "M30"};
  expectVerified(run(away, boringSetup(0.0)), __LINE__);
  // Shift the wrong way: the insert goes into the wall (line 9).
  const auto wrong = run({"G01 Z-10. F50.", "M19", "G00 X50.5", "G00 Z25.", "M30"}, boringSetup(0.0));
  const Issue* is = findIssue(wrong, IssueKind::kRapidIntoStock, 9);
  CAM_ASSERT(is != nullptr);
  CAM_EXPECT(is->bodies[0] == "insert");
  // M05 instead of M19: the spindle stops at an unknown angle, so the shift cannot be verified.
  const auto m05 = run({"G01 Z-10. F50.", "M05", "G00 X49.5", "G00 Z25.", "M30"}, boringSetup(0.0));
  CAM_EXPECT(m05.status == RunStatus::kCannotVerify && !hasError(m05));
  CAM_EXPECT(findIssue(m05, IssueKind::kCannotVerify, 9) != nullptr);
  // A straight retract on the wall with the spindle oriented: the insert rides on the bore
  // wall at zero clearance, below the stock resolution (stated in machine_sim.h).
  expectVerified(run({"G01 Z-10. F50.", "M19", "G00 Z25.", "M30"}, boringSetup(0.0)), __LINE__);
}

CAM_TEST(MachineBoring, OrientedInsertBesideThePart) {
  // Left of the part (X-4: the bar spans X-7..-1, the insert circle X-9..1), oriented, lowered
  // to Z-10. Insert pointing +X reaches 1 mm into the part; pointing -X it is clear. A turning
  // spindle (the full circle) would be in the part either way.
  const std::vector<std::string> body = {"G00 X-4. Y30.", "M19", "G00 Z-10.", "G00 Z25.", "M30"};
  const auto into = run(body, boringSetup(0.0));
  const Issue* is = findIssue(into, IssueKind::kRapidIntoStock, 9);
  CAM_ASSERT(is != nullptr);
  CAM_EXPECT(is->bodies[0] == "insert" && is->bodies[1] == "stock");
  expectVerified(run(body, boringSetup(180.0)), __LINE__);
  const auto turning = run({"G00 X-4. Y30.", "G00 Z-10.", "G00 Z25.", "M30"}, boringSetup(180.0));
  CAM_EXPECT(findIssue(turning, IssueKind::kRapidIntoStock, 8) != nullptr);
}
