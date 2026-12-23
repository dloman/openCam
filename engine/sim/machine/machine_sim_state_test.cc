// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
// Machine simulation (package V4) driven by the interpreter's per-motion state and event stream:
// G53 machine-coordinate moves, offset changes (G10, G52, G92), the job's G52 at start, G43/G49
// between motions, and the result data for the browser (swept paths, contact points,
// pass-through). Fake CollisionWorld; exact expected machine positions.
#include <cmath>
#include <cstdio>

#include "engine/sim/machine/machine_sim.h"
#include "engine/sim/machine/test_setup.h"
#include "engine/testing/cam_test.h"

using namespace cam;
using namespace cam::sim::machine;
using namespace cam::sim::machine::testing;
namespace setup = cam::sim::setup;

namespace {
// Line numbers: "%" is line 1, so the n-th string below is line n + 1.
const std::vector<std::string> kHeader = {"O0003", "G90 G17 G40 G49 G80 G21"};  // lines 2, 3

MachineSimResult run(const std::vector<std::string>& body, setup::Setup s = viseSetup(), const SimOptions& o = {},
                     const std::map<int, std::string>& subs = {}) {
  std::vector<std::string> lines = kHeader;
  lines.insert(lines.end(), body.begin(), body.end());
  for (const auto& [n, text] : subs) s.job.subprograms.push_back({n, "O" + std::to_string(n) + ".nc"});
  auto r = runProgramOnMachine(s, program(lines), "", subs, fakeFactory(), o);
  if (!r.ok()) {
    MachineSimResult bad;
    Issue is;
    is.message = "run failed: " + r.error().message;
    bad.issues.push_back(is);
    return bad;
  }
  return r.value();
}

// End of the last swept path on `line` (machine X/Y/Z).
const SweptPath* pathOn(const MachineSimResult& r, int line) {
  const SweptPath* found = nullptr;
  for (const auto& p : r.sweptPaths)
    if (p.line == line && p.kind != PathKind::kToolChangeMove) found = &p;
  return found;
}

bool near(const Vec3& a, const Vec3& b, double tol = 1e-9) {
  return std::fabs(a.x - b.x) <= tol && std::fabs(a.y - b.y) <= tol && std::fabs(a.z - b.z) <= tol;
}

void expectEnd(const MachineSimResult& r, int line, Vec3 expected, int srcLine) {
  const SweptPath* p = pathOn(r, line);
  if (!p || p->joints.empty() || !near(p->joints.back(), expected)) {
    std::string got = p && !p->joints.empty() ? std::to_string(p->joints.back().x) + " " +
                                                    std::to_string(p->joints.back().y) + " " +
                                                    std::to_string(p->joints.back().z)
                                              : "no path";
    ::cam::testing::reportFailure(__FILE__, srcLine, "line " + std::to_string(line) + ": machine end " + got + "\n" +
                                                         describe(r));
  }
}
#define EXPECT_END(r, line, x, y, z) expectEnd((r), (line), Vec3{(x), (y), (z)}, __LINE__)

bool verified(const MachineSimResult& r) {
  if (r.status != RunStatus::kVerified) std::printf("%s", describe(r).c_str());
  return r.status == RunStatus::kVerified && r.simulatedMotions == r.interpretedMotions;
}

// Common start: T1 at X50 Y30 Z25 in G54 (machine -300, -170, -400 + 95 + 25 = -280).
const std::vector<std::string> kStart = {"T1 M06", "G00 G90 G54 X50. Y30. S8000 M03", "G43 H01 Z25. M08"};  // 4-6
std::vector<std::string> start(std::vector<std::string> more) {
  std::vector<std::string> v = kStart;
  v.insert(v.end(), more.begin(), more.end());
  return v;
}
}  // namespace

// --- G53 -----------------------------------------------------------------------------------

CAM_TEST(MachineSimState, G53RetractAndPark) {
  // G53 G49 Z0.: straight up to machine Z0 (no tool length); G53 X.. Y..: park in machine
  // coordinates, Z stays.
  const auto r = run(start({"G53 G49 Z0.", "G53 X-100. Y-50.", "M30"}));
  CAM_EXPECT(verified(r));
  EXPECT_END(r, 6, -300.0, -170.0, -280.0);
  EXPECT_END(r, 7, -300.0, -170.0, 0.0);
  EXPECT_END(r, 8, -100.0, -50.0, 0.0);
  CAM_EXPECT(pathOn(r, 7)->kind == PathKind::kMachineCoordinates);
}

CAM_TEST(MachineSimState, G53XYWhileG43Active) {
  // The interpreter allows G53 X/Y with G43 active: Z does not move, X/Y go to machine values.
  const auto r = run(start({"G53 X-120. Y-60.", "G00 X50. Y30.", "M30"}));
  CAM_EXPECT(verified(r));
  EXPECT_END(r, 7, -120.0, -60.0, -280.0);
  // Back in G54 afterwards (X/Y named, absolute): the interpreter's start is unknown, the
  // machine's is not; the move is placed from the machine position.
  EXPECT_END(r, 8, -300.0, -170.0, -280.0);
  // G53 Z with G43 active: the interpreter refuses it (program G53 G49 Z..): cannot verify.
  const auto z = run(start({"G53 Z0.", "M30"}));
  CAM_EXPECT(z.status == RunStatus::kCannotVerify);
  CAM_EXPECT(findIssue(z, IssueKind::kCannotVerify, 7) != nullptr);
}

CAM_TEST(MachineSimState, G53AtProgramStartAndOverTravel) {
  // "G00 G53 Z0." before the first M06 is accepted like "G91 G28 Z0." (the interpreter models
  // G53 only in G00).
  const auto r = run({"G00 G53 Z0.", "T1 M06", "G00 G90 G54 X50. Y30.", "M30"});
  CAM_EXPECT(verified(r));
  // A G53 past travel is an over-travel error on its line.
  const auto o = run(start({"G53 G49 Z0.", "G53 X-800.", "M30"}));
  const Issue* is = findIssue(o, IssueKind::kAxisOverTravel, 8);
  CAM_ASSERT(is != nullptr);
  CAM_EXPECT(is->axis == "X" && is->value == -800.0 && is->limit == -762.0);
}

CAM_TEST(MachineSimState, G53G49WithoutZMakesZUnknown) {
  // G49 in a G53 block that does not move Z: the control may move Z to drop the offset.
  const auto r = run(start({"G53 G49 X-100.", "G00 X60.", "M30"}));
  CAM_EXPECT(r.status == RunStatus::kCannotVerify);
  CAM_EXPECT(findIssue(r, IssueKind::kCannotVerify, 8) != nullptr);
}

// --- offset changes ------------------------------------------------------------------------

CAM_TEST(MachineSimState, G10WorkOffsetAbsoluteAndIncremental) {
  auto s = viseSetup();
  s.job.workOffsets.push_back({"G55", {-300, -150, -400}});
  // G10 L2 P2 X-310.: G55 X changes, Y/Z keep the job's values.
  const auto a = run(start({"G10 L2 P2 X-310.", "G55 X0. Y0.", "M30"}), s);
  CAM_EXPECT(verified(a));
  EXPECT_END(a, 8, -310.0, -150.0, -280.0);
  CAM_ASSERT(a.offsetChanges.size() == 1);
  CAM_EXPECT(a.offsetChanges[0].target == "G55" && a.offsetChanges[0].line == 7);
  // In G91 the values add; the change to the active G54 moves nothing, the next X move goes to
  // the new offset.
  const auto b = run(start({"G91 G10 L2 P1 X5.", "G90", "G00 X50.", "M30"}), s);
  CAM_EXPECT(verified(b));
  EXPECT_END(b, 9, -295.0, -170.0, -280.0);
  // G10 L20 (G154 P n) the job does not give, partly set: the axes it does not set are unknown.
  const auto c = run(start({"G10 L20 P5 X-320.", "G114 G00 X0. Y0.", "M30"}), s);   // G114 = G154 P5
  CAM_EXPECT(c.status != RunStatus::kVerified);
  bool unknownY = false;   // (the pre-run check also reports G154 P5 missing from the job)
  for (const auto& is : c.issues)
    unknownY = unknownY || (is.line == 8 && is.severity == Severity::kCannotVerify &&
                            is.message.find("G154 P5 Y is not known") != std::string::npos);
  CAM_EXPECT(unknownY);
}

CAM_TEST(MachineSimState, G52LocalShift) {
  // G52 X10. Y5.: machine = G54 + shift + position.
  const auto r = run(start({"G52 X10. Y5.", "G00 X40. Y25.", "G52 X0. Y0.", "G00 X50. Y30.", "M30"}));
  CAM_EXPECT(verified(r));
  EXPECT_END(r, 8, -350.0 + 10.0 + 40.0, -200.0 + 5.0 + 25.0, -280.0);
  EXPECT_END(r, 10, -300.0, -170.0, -280.0);
  // G91 after G52: the interpreter's shifted start agrees with the machine (no cannot-verify).
  const auto g = run(start({"G52 X10.", "G91 G00 X5.", "G90", "M30"}));
  CAM_EXPECT(verified(g));
  EXPECT_END(g, 8, -295.0, -170.0, -280.0);
  // The shift is reported with issues: an over-travel in the shifted frame.
  const auto o = run(start({"G52 X-500.", "G00 X50.", "M30"}));
  const Issue* is = findIssue(o, IssueKind::kAxisOverTravel, 8);
  CAM_ASSERT(is != nullptr);
  CAM_EXPECT(is->localShift.x == -500.0 && is->value == -800.0);
}

CAM_TEST(MachineSimState, G92ShiftKeepsTheMachineStill) {
  // At X50 Y30 (machine -300, -170): G92 X0 Y0 makes that point read zero; X10 is then 10 mm
  // further in machine X.
  const auto r = run(start({"G92 X0. Y0.", "G00 X10.", "M30"}));
  CAM_EXPECT(verified(r));
  EXPECT_END(r, 8, -290.0, -170.0, -280.0);
  const auto g = run(start({"G92 X0. Y0.", "G91 G00 X10. Y-5.", "G90", "M30"}));
  CAM_EXPECT(verified(g));
  EXPECT_END(g, 8, -290.0, -175.0, -280.0);
}

CAM_TEST(MachineSimState, G52AtStartOfTheJob) {
  // A G52 left on the control shifts every position.
  auto s = viseSetup();
  s.job.g52AtStart = Vec3{5, 0, 0};
  const auto r = run(start({"G00 X60.", "M30"}), s);
  CAM_EXPECT(verified(r));
  EXPECT_END(r, 5, -295.0, -170.0, 0.0);   // after M06: Z at the tool-change height
  EXPECT_END(r, 7, -285.0, -170.0, -280.0);
  // A program that changes G52 while the job starts with a non-zero G52: cannot verify there.
  const auto c = run(start({"G52 X1.", "G00 X60.", "M30"}), s);
  CAM_EXPECT(findIssue(c, IssueKind::kCannotVerify, 7) != nullptr);
  CAM_EXPECT(c.status == RunStatus::kCannotVerify);
  // "unset": every run is cannot verify (setup issue, line 0).
  auto u = viseSetup();
  u.job.g52AtStart.reset();
  const auto d = run(start({"G00 X60.", "M30"}), u);
  CAM_EXPECT(d.status == RunStatus::kCannotVerify);
  bool setupIssue = false;
  for (const auto& is : d.issues)
    setupIssue = setupIssue || (is.line == 0 && is.message.find("g52_at_start") != std::string::npos);
  CAM_EXPECT(setupIssue);
}

CAM_TEST(MachineSimState, G10ToolLengthIsRefusedWhereUsed) {
  // G10 L10 changes H5; the interpreter refuses a later G43 H5 (cannot verify), never a pass.
  const auto r = run({"G10 L10 P5 R70.", "T5 M06", "G00 G90 G54 X50. Y30. S8000 M03", "G43 H05 Z25.", "M30"});
  CAM_EXPECT(r.status == RunStatus::kCannotVerify);
  CAM_EXPECT(findIssue(r, IssueKind::kCannotVerify, 7) != nullptr);
}

// --- G43 / G49 between motions -------------------------------------------------------------

CAM_TEST(MachineSimState, G49LineBetweenMotionsMakesZUnknown) {
  const auto r = run(start({"G49", "X60.", "M30"}));
  CAM_EXPECT(r.status == RunStatus::kCannotVerify);
  CAM_EXPECT(findIssue(r, IssueKind::kCannotVerify, 8) != nullptr);
  // G49 that drops nothing (none active) leaves Z known: the safety line at the top is fine.
  CAM_EXPECT(verified(run(start({"G00 X60.", "M30"}))));
}

CAM_TEST(MachineSimState, G43InsideASubprogramCallIsSeenOnTheNextMotion) {
  // O100 switches to H5 without a Z move and returns; the X move after the call sees the new
  // state on its motion: Z unknown, cannot verify (the flow went through M98/M99).
  const auto r = run(start({"M98 P100", "X60.", "M30"}), viseSetup(), {}, {{100, "O100\nG43 H05\nM99\n"}});
  CAM_EXPECT(r.status == RunStatus::kCannotVerify);
  CAM_EXPECT(findIssue(r, IssueKind::kCannotVerify, 8) != nullptr);
  // A subprogram that only moves is followed through the call.
  const auto ok = run(start({"M98 P101", "X60.", "M30"}), viseSetup(), {}, {{101, "O101\nG00 X70.\nM99\n"}});
  CAM_EXPECT(verified(ok));
  EXPECT_END(ok, 8, -290.0, -170.0, -280.0);
}

CAM_TEST(MachineSimState, ToolLengthCheckedWhenZIsPlaced) {
  // H1 stays active across a change to T5 (gauge 60): the first Z move with that pair is a
  // tool length mismatch; an X/Y-only move is not.
  SimOptions stay;
  stay.toolChangeXY = ToolChangeXY::kStay;
  const auto xy = run(start({"T5 M06", "G00 X60.", "M30"}), viseSetup(), stay);
  for (const auto& is : xy.issues) CAM_EXPECT(is.kind != IssueKind::kToolLengthMismatch);
  const auto z = run(start({"T5 M06", "G00 Z30.", "M30"}), viseSetup(), stay);
  const Issue* is = findIssue(z, IssueKind::kToolLengthMismatch, 6);  // the G43 H01 line
  CAM_ASSERT(is != nullptr);
  CAM_EXPECT(is->value == 95.0 && is->limit == 60.0 && is->tool == 5);
}

// --- G28 machine home, tool change X/Y (machine-file keys) -----------------------------------

CAM_TEST(MachineSimState, ToolChangeXYFromTheMachineFile) {
  // After M06 a G91 X move needs X: unknown unless the machine file (or SimOptions) says.
  const std::vector<std::string> body = start({"G00 X60.", "G91 G28 Z0.", "T3 M06", "G00 X10.", "M30"});  // 7-11
  const auto unknown = run(body);
  CAM_EXPECT(unknown.status == RunStatus::kCannotVerify);
  CAM_EXPECT(findIssue(unknown, IssueKind::kCannotVerify, 10) != nullptr);
  auto s = viseSetup();
  s.machine.profile.toolChangeXY = setup::ToolChangeXYSetting::kStay;
  const auto stay = run(body, s);
  CAM_EXPECT(verified(stay));
  EXPECT_END(stay, 10, -280.0, -170.0, 0.0);
  // The machine file decides over SimOptions when it is set.
  s.machine.profile.toolChangeXY = setup::ToolChangeXYSetting::kToolChangePosition;
  SimOptions o;
  o.toolChangeXY = ToolChangeXY::kStay;
  const auto moved = run(body, s, o);
  // X/Y went to the tool-change position (0, 0): the interpreter's X start is not there.
  CAM_EXPECT(moved.status == RunStatus::kCannotVerify);
  CAM_EXPECT(findIssue(moved, IssueKind::kCannotVerify, 10) != nullptr);
}

CAM_TEST(MachineSimState, G91ZAfterG28FollowsG28CancelsLengthOffset) {
  // Lines 7-11: home Z with H1 active, load T3 (H3 115), G91 G43 H03 Z-200., back to G90.
  const std::vector<std::string> body =
      start({"G91 G28 Z0.", "T3 M06", "G43 H03 Z-200.", "G90 G00 Z30.", "M30"});
  auto s = viseSetup();
  s.machine.profile.toolChangeXY = setup::ToolChangeXYSetting::kStay;
  // G28 cancels G43: from machine Z0 with no H, Z-200 with H3: machine Z = 0 - 200 + 115.
  s.machine.profile.g28CancelsLengthOffset = setup::YesNoSetting::kYes;
  const auto cancels = run(body, s);
  CAM_EXPECT(verified(cancels));
  EXPECT_END(cancels, 9, -300.0, -170.0, -85.0);
  EXPECT_END(cancels, 10, -300.0, -170.0, -400.0 + 115.0 + 30.0);
  // G28 keeps G43 H1: the move is the increment plus the change of H: 0 - 200 + (115 - 95).
  s.machine.profile.g28CancelsLengthOffset = setup::YesNoSetting::kNo;
  const auto keeps = run(body, s);
  CAM_EXPECT(verified(keeps));
  EXPECT_END(keeps, 9, -300.0, -170.0, -180.0);
  // Not known: the G91 Z after G28 cannot be placed.
  s.machine.profile.g28CancelsLengthOffset = setup::YesNoSetting::kUnset;
  const auto unset = run(body, s);
  CAM_EXPECT(unset.status == RunStatus::kCannotVerify);
  CAM_EXPECT(findIssue(unset, IssueKind::kCannotVerify, 9) != nullptr);
}

// --- result data ---------------------------------------------------------------------------

CAM_TEST(MachineSimState, SweptPathsCoverEveryMotionAndToolChange) {
  SimOptions stay;
  stay.toolChangeXY = ToolChangeXY::kStay;
  auto s = viseSetup();
  s.machine.profile.skipSameToolChange = setup::OnOffSetting::kOff;
  const auto r = run(start({"G00 X60. Y35.", "T5 M06", "G43 H05 Z30.", "M30"}), s, stay);
  CAM_EXPECT(verified(r));
  // Motions 0..3 plus one tool-change retract (the first M06 starts from an unknown position).
  std::size_t moves = 0, toolMoves = 0;
  for (const auto& p : r.sweptPaths) (p.kind == PathKind::kToolChangeMove ? toolMoves : moves)++;
  CAM_EXPECT(moves == r.simulatedMotions && toolMoves == r.toolChangeMoves && toolMoves == 1);
  // Execution order; the tool-change move carries the next motion's index and the old tool.
  const SweptPath* tc = nullptr;
  for (const auto& p : r.sweptPaths)
    if (p.kind == PathKind::kToolChangeMove) tc = &p;
  CAM_ASSERT(tc != nullptr);
  CAM_EXPECT(tc->motionIndex == 3 && tc->tool == 1 && tc->line == 8);
  CAM_ASSERT(tc->joints.size() == 2);
  CAM_EXPECT(near(tc->joints[0], {-290.0, -165.0, -280.0}) && near(tc->joints[1], {-290.0, -165.0, 0.0}));
  // A two-axis rapid at equal rates has a dog-leg alternate: X (10 mm) and Y (5 mm) start
  // together, Y arrives first.
  const SweptPath* xy = pathOn(r, 7);
  CAM_ASSERT(xy != nullptr && xy->kind == PathKind::kRapid);
  CAM_ASSERT(xy->alternates.size() == 1);
  CAM_ASSERT(xy->alternates[0].size() == 3);
  CAM_EXPECT(near(xy->alternates[0][1], {-295.0, -165.0, -280.0}));   // both moved 5 mm
  CAM_EXPECT(near(xy->joints.back(), {-290.0, -165.0, -280.0}));
  // The first XY move after M06 comes from an unknown position (accepted by separation).
  CAM_EXPECT(pathOn(r, 5)->fromUnknown);
  // Pass-through of the interpreter's events.
  int toolChanges = 0, coolant = 0;
  for (const auto& e : r.events) {
    toolChanges += e.kind == sim::EventKind::kToolChange;
    coolant += e.kind == sim::EventKind::kCoolant;
  }
  CAM_EXPECT(toolChanges == 2 && coolant == 1);
}

CAM_TEST(MachineSimState, ContactPointsInMachineAndWorkCoordinates) {
  // Rapid through the fixed jaw (vise_basic): the tool edge (r 5) meets the jaw end at work X-30.
  const auto r = run({"T1 M06", "G00 G90 G54 X-40. Y-10. S8000 M03", "G43 H01 Z25. M08", "G00 Z-8.", "G00 X50.",
                      "G00 Z25.", "M30"});
  const Issue* is = findIssue(r, IssueKind::kFixtureContact, 8);
  CAM_ASSERT(is != nullptr && is->hasContactPoint);
  CAM_EXPECT_NEAR(is->contactWork.x, -30.0, 1e-3);
  CAM_EXPECT(is->contactWork.y >= -20.0 - 1e-6 && is->contactWork.y <= 0.0 + 1e-6);
  CAM_EXPECT(is->contactWork.z >= -8.0 - 1e-6 && is->contactWork.z <= -5.0 + 1e-6);
  CAM_EXPECT(near(is->contactWork, is->movingPointWork, 1e-3));   // touching
  // Machine frame = work + part zero, posed at the contact: the difference of the two points
  // is the same in both frames (pure translations).
  CAM_EXPECT(near(is->contactMachine - is->movingPointMachine, is->contactWork - is->movingPointWork, 1e-9));
  // Near miss 1 mm above the jaw tops: the two points are 1 mm apart, vertically.
  const auto n = run({"T1 M06", "G00 G90 G54 X-20. Y-10. S8000 M03", "G43 H01 Z25. M08", "G00 Z-4.", "X120.",
                      "G00 Z25.", "M30"});
  const Issue* nm = findIssue(n, IssueKind::kNearMiss, 8);
  CAM_ASSERT(nm != nullptr && nm->hasContactPoint);
  CAM_EXPECT_NEAR(nm->movingPointWork.z - nm->contactWork.z, 1.0, 1e-5);
  CAM_EXPECT_NEAR(nm->contactWork.z, -5.0, 1e-5);
}
