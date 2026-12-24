// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
// Card V13: NC programs replayed end to end on the synthetic table-table B/C machine
// (test_setup.h tableTableSetup) with the FCL CollisionWorld: MachineSim with rotary words from
// the interpreter, the posed checks and the dexel stock of rotary_replay.h. Cases: 3+2 index
// then cut (verified), an index that swings a clamp into the tool and head (fixture contact), a
// tilted cut whose holder reaches the part (holder contact), a rapid into the stock while tilted,
// a rapid into material that only an earlier tilt left (an undercut), a simultaneous B/C feed
// move, unset options (cannot verify, naming the option), an unknown rotary start (cannot
// verify), option mismatches, travel, determinism (two runs byte-identical, and the dexel stock
// hash fixed here so the WebAssembly build checks the same bits).
#include <cmath>
#include <string>
#include <vector>

#include "engine/sim/machine/machine_sim.h"
#include "engine/sim/machine/result_dump.h"
#include "engine/sim/machine/test_setup.h"
#include "engine/testing/cam_test.h"

using namespace cam;
using namespace cam::sim::machine;
using cam::sim::machine::testing::boxFixture;
using cam::sim::machine::testing::describe;
using cam::sim::machine::testing::fclFactory;
using cam::sim::machine::testing::findIssue;
using cam::sim::machine::testing::program;
using cam::sim::machine::testing::rotaryRunOptions;
using cam::sim::machine::testing::runRotaryText;
using cam::sim::machine::testing::tableTableSetup;

namespace {

bool hasMessage(const MachineSimResult& r, const std::string& text) {
  for (const auto& is : r.issues)
    if (is.message.find(text) != std::string::npos) return true;
  return false;
}

// Line numbers: "%" is line 1.
const std::vector<std::string> kIndexThenCut = {
    "T1 M06",                 // 2
    "G0 G90 G54 B90. C0.",    // 3: index (only B turns)
    "S8000 M3",               // 4
    "G43 H1 Z100.",           // 5
    "G0 X50. Y0.",            // 6: over the tilted stock (old -X side, now on top at z 25)
    "G1 Z20. F500.",          // 7: 5 mm into it
    "G1 Y10.",                // 8
    "G0 Z100.",               // 9
    "G0 B0.",                 // 10: back
    "M30",                    // 11
};

}  // namespace

CAM_TEST(RotaryReplay, IndexThenCutVerifies) {
  auto r = runRotaryText(tableTableSetup(), program(kIndexThenCut), fclFactory(), rotaryRunOptions());
  CAM_ASSERT(r.ok());
  CAM_EXPECT(r.value().status == RunStatus::kVerified);
  if (r.value().status != RunStatus::kVerified) std::printf("%s", describe(r.value()).c_str());
  CAM_EXPECT(r.value().simulatedMotions == r.value().interpretedMotions);
  // The swept paths carry the rotary joints; the index motion goes B0 -> B90.
  bool sawIndex = false;
  for (const auto& p : r.value().sweptPaths) {
    CAM_EXPECT(p.rotary.size() == p.joints.size());
    if (p.line == 3 && p.rotary.size() == 2) {
      sawIndex = true;
      CAM_EXPECT_NEAR(p.rotary[0].at("B"), 0.0, 1e-12);
      CAM_EXPECT_NEAR(p.rotary[1].at("B"), 3.141592653589793 / 2, 1e-12);
    }
  }
  CAM_EXPECT(sawIndex);
  CAM_EXPECT(r.value().stockHash != 0);
  // The cut removed material: the final stock differs from an uncut run's.
  auto uncut = runRotaryText(tableTableSetup(), program({"T1 M06", "G0 G90 G54 B90. C0.", "M30"}), fclFactory(),
                             rotaryRunOptions());
  CAM_ASSERT(uncut.ok());
  CAM_EXPECT(uncut.value().stockHash != r.value().stockHash);
}

CAM_TEST(RotaryReplay, IndexSwingsClampIntoTheHead) {
  cam::sim::setup::Setup s = tableTableSetup();
  // A tall clamp at x 40..55: clear of the tool at B0 (35 mm sideways), swung up into the tool
  // and the nose by B-30 (its corner reaches radius 179 mm from the B axis).
  s.job.fixtures.push_back(boxFixture("clamp", {40, -5, 0}, {55, 5, 170}));
  auto r = runRotaryText(s, program({"T1 M06", "G0 G90 G54 B0. C0.", "G43 H1 Z100.", "G0 B-30.", "M30"}), fclFactory(),
                         rotaryRunOptions());
  CAM_ASSERT(r.ok());
  const Issue* is = findIssue(r.value(), IssueKind::kFixtureContact, 5);
  CAM_ASSERT(is != nullptr);
  CAM_EXPECT(is->bodies.size() == 2 && is->bodies[1] == "clamp");
  CAM_EXPECT(r.value().status == RunStatus::kIssuesFound);
  // The axes of the contact include the rotary joint (between B0 and B-30).
  bool b = false;
  for (const auto& a : is->axes)
    if (a.address == "B") b = a.value < 0 && a.value > -30 * 3.141592653589793 / 180;
  CAM_EXPECT(b);
}

CAM_TEST(RotaryReplay, TiltedCutHolderHitsThePart) {
  // At B90 the stock's old -X side is on top at z 25 over x 40..60. A plunge to z -10 at X50
  // takes the holder (30 mm above the tip, r 16) 15 mm into it.
  auto r = runRotaryText(tableTableSetup(),
                         program({"T1 M06", "G0 G90 G54 B90. C0.", "S8000 M3", "G43 H1 Z100.", "G0 X50. Y0.",
                                  "G0 Z30.", "G1 Z-10. F300.", "G0 Z100.", "M30"}),
                         fclFactory(), rotaryRunOptions());
  CAM_ASSERT(r.ok());
  const Issue* is = findIssue(r.value(), IssueKind::kHolderContact, 8);
  CAM_ASSERT(is != nullptr);
  CAM_EXPECT(is->bodies[0] == "holder" && is->bodies[1] == "stock");
  CAM_EXPECT(!is->stockSnapshot.empty());
  CAM_EXPECT(findIssue(r.value(), IssueKind::kDexelHolderContact, 8) != nullptr);
  CAM_EXPECT(r.value().status == RunStatus::kIssuesFound);
  // A plunge whose holder stays above the stock (to z 10: holder bottom at 40) has no holder
  // contact; the shank (10 mm above the 20 mm flutes) still rides in its own cut.
  auto ok = runRotaryText(tableTableSetup(),
                          program({"T1 M06", "G0 G90 G54 B90. C0.", "S8000 M3", "G43 H1 Z100.", "G0 X50. Y0.",
                                   "G0 Z30.", "G1 Z10. F300.", "G0 Z100.", "M30"}),
                          fclFactory(), rotaryRunOptions());
  CAM_ASSERT(ok.ok());
  CAM_EXPECT(ok.value().status == RunStatus::kVerified);
  if (ok.value().status != RunStatus::kVerified) std::printf("%s", describe(ok.value()).c_str());
}

CAM_TEST(RotaryReplay, RapidIntoStockWhileTilted) {
  auto r = runRotaryText(tableTableSetup(),
                         program({"T1 M06", "G0 G90 G54 B90. C0.", "S8000 M3", "G43 H1 Z100.", "G0 X50. Y0.",
                                  "G0 Z20.", "M30"}),
                         fclFactory(), rotaryRunOptions());
  CAM_ASSERT(r.ok());
  const Issue* is = findIssue(r.value(), IssueKind::kRapidIntoStock, 7);
  CAM_ASSERT(is != nullptr);
  CAM_EXPECT(is->bodies[0] == "flutes" && is->bodies[1] == "stock");
  CAM_EXPECT(is->hasContactPoint);
  CAM_EXPECT(findIssue(r.value(), IssueKind::kDexelRapidIntoStock, 7) != nullptr);
  // At B0 the same position is beside the stock (x 50 > 25 + 5): clear.
  auto clear = runRotaryText(tableTableSetup(),
                             program({"T1 M06", "G0 G90 G54 B0. C0.", "S8000 M3", "G43 H1 Z100.", "G0 X50. Y0.",
                                      "G0 Z20.", "M30"}),
                             fclFactory(), rotaryRunOptions());
  CAM_ASSERT(clear.ok());
  CAM_EXPECT(clear.value().status == RunStatus::kVerified);
  if (clear.value().status != RunStatus::kVerified) std::printf("%s", describe(clear.value()).c_str());
}

CAM_TEST(RotaryReplay, RapidIntoUndercutMaterialLeftByAnEarlierTilt) {
  // At B90 a slot is cut 10 mm deep into the old -X side near the top: the tool at X57 spans
  // x' 52..62, i.e. the old z 52..62 band (2 mm past the top, so no sliver of the top face is
  // left), and its end at Z15 is the old x -15. Back at B0, the material under that band (old z
  // 40..52) is still there: a rapid down the old -X wall at x -20 to z 45 hits it although the
  // band above was cut (a height map could not hold this).
  auto run = [](const char* last) {
    return runRotaryText(tableTableSetup(),
                         program({"T1 M06", "G0 G90 G54 B90. C0.", "S8000 M3", "G43 H1 Z100.", "G0 X57. Y-40.",
                                  "G0 Z15.", "G1 Y40. F500.", "G0 Z100.", "G0 B0.", "G0 X-20. Y0.", last, "M30"}),
                         fclFactory(), rotaryRunOptions());
  };
  auto r = run("G0 Z45.");
  CAM_ASSERT(r.ok());
  CAM_EXPECT(findIssue(r.value(), IssueKind::kRapidIntoStock, 12) != nullptr);
  if (!findIssue(r.value(), IssueKind::kRapidIntoStock, 12)) std::printf("%s", describe(r.value()).c_str());
  // The slot itself is cut: the same rapid stopping in the cut band (z 54, 2 mm above its floor)
  // is clear.
  auto ok = run("G0 Z54.");
  CAM_ASSERT(ok.ok());
  CAM_EXPECT(findIssue(ok.value(), IssueKind::kRapidIntoStock, 12) == nullptr);
  CAM_EXPECT(ok.value().status == RunStatus::kVerified);
  if (ok.value().status != RunStatus::kVerified) std::printf("%s", describe(ok.value()).c_str());
}

namespace {
// Tool at the stock top centre (z 60) cutting 2 mm deep at X10, then the table turns C a quarter
// and B a little while the tool cuts: a simultaneous B/C feed move (joint-linear, non-TCP).
const std::vector<std::string> kSimultaneous = {
    "T1 M06",                       // 2
    "G0 G90 G54 B0. C0.",           // 3
    "S8000 M3",                     // 4
    "G43 H1 Z100.",                 // 5
    "G0 X10. Y0.",                  // 6
    "G1 Z58. F300.",                // 7
    "G1 B5. C90. F1000.",           // 8: simultaneous B/C
    "G0 Z100.",                     // 9
    "M30",                          // 10
};
}  // namespace

CAM_TEST(RotaryReplay, SimultaneousFeedMove) {
  auto r = runRotaryText(tableTableSetup(), program(kSimultaneous), fclFactory(), rotaryRunOptions());
  CAM_ASSERT(r.ok());
  CAM_EXPECT(r.value().status == RunStatus::kVerified);
  if (r.value().status != RunStatus::kVerified) std::printf("%s", describe(r.value()).c_str());
  bool saw = false;
  for (const auto& p : r.value().sweptPaths)
    if (p.line == 8) {
      saw = true;
      CAM_ASSERT(p.rotary.size() == 2);
      CAM_EXPECT_NEAR(p.rotary[1].at("C"), 3.141592653589793 / 2, 1e-12);
    }
  CAM_EXPECT(saw);
}

CAM_TEST(RotaryReplay, UnsetOptionsCannotVerifyNamingTheOption) {
  auto o = rotaryRunOptions();
  o.interp.rotaryAxes["B"].interpolation = RotaryInterpolation::kUnset;
  o.sim.rotaryAxes["B"].interpolation = RotaryInterpolation::kUnset;
  auto r = runRotaryText(tableTableSetup(), program(kSimultaneous), fclFactory(), o);
  CAM_ASSERT(r.ok());
  CAM_EXPECT(r.value().status == RunStatus::kCannotVerify);
  CAM_EXPECT(hasMessage(r.value(), "rotary.B.interpolation"));
  // Rapid path unset: a rapid that turns B with X.
  auto p = rotaryRunOptions();
  p.interp.rapidPath = RapidPath::kUnset;
  p.sim.rapidPath = RapidPath::kUnset;
  auto q = runRotaryText(tableTableSetup(), program({"T1 M06", "G0 G90 G54 X10. B30.", "M30"}), fclFactory(), p);
  CAM_ASSERT(q.ok());
  CAM_EXPECT(q.value().status == RunStatus::kCannotVerify);
  CAM_EXPECT(hasMessage(q.value(), "rapid_path"));
  // Work-offset pose unset.
  auto w = rotaryRunOptions();
  w.sim.workOffsetPose.erase("C");
  auto x = runRotaryText(tableTableSetup(), program(kIndexThenCut), fclFactory(), w);
  CAM_ASSERT(x.ok());
  CAM_EXPECT(x.value().status == RunStatus::kCannotVerify);
  CAM_EXPECT(hasMessage(x.value(), "work_offset_pose unset"));
  // The simulator's options must be the interpreter's.
  auto m = rotaryRunOptions();
  m.sim.rapidPath = RapidPath::kIndependentAxes;
  auto y = runRotaryText(tableTableSetup(), program(kIndexThenCut), fclFactory(), m);
  CAM_ASSERT(y.ok());
  CAM_EXPECT(y.value().status == RunStatus::kCannotVerify);
  CAM_EXPECT(hasMessage(y.value(), "differs from the interpreter's"));
}

CAM_TEST(RotaryReplay, UnknownRotaryStartCannotVerify) {
  auto o = rotaryRunOptions();
  o.sim.initialRotary.clear();
  o.interp.rotaryStart.clear();
  auto r = runRotaryText(tableTableSetup(), program(kIndexThenCut), fclFactory(), o);
  CAM_ASSERT(r.ok());
  CAM_EXPECT(r.value().status == RunStatus::kCannotVerify);
  const Issue* is = findIssue(r.value(), IssueKind::kCannotVerify, 3);
  CAM_ASSERT(is != nullptr);
  CAM_EXPECT(is->message.find("position at the start of this motion is not known") != std::string::npos);
  // After the first absolute words both joints are known: nothing else is refused.
  int cv = 0;
  for (const auto& i : r.value().issues) cv += i.severity == Severity::kCannotVerify;
  CAM_EXPECT(cv == 1);
  if (cv != 1) std::printf("%s", describe(r.value()).c_str());
}

CAM_TEST(RotaryReplay, RotaryOverTravel) {
  auto r = runRotaryText(tableTableSetup(), program({"T1 M06", "G0 G90 G54 B0. C0.", "G0 B120.", "M30"}), fclFactory(),
                         rotaryRunOptions());
  CAM_ASSERT(r.ok());
  const Issue* is = findIssue(r.value(), IssueKind::kAxisOverTravel, 4);
  CAM_ASSERT(is != nullptr);
  CAM_EXPECT(is->axis == "B");
  CAM_EXPECT(is->message.find("deg") != std::string::npos);
}

CAM_TEST(RotaryReplay, TwoRunsByteIdenticalAndStockHashFixed) {
  auto a = runRotaryText(tableTableSetup(), program(kSimultaneous), fclFactory(), rotaryRunOptions());
  auto b = runRotaryText(tableTableSetup(), program(kSimultaneous), fclFactory(), rotaryRunOptions());
  CAM_ASSERT(a.ok() && b.ok());
  CAM_EXPECT(dumpResult(a.value()) == dumpResult(b.value()));
  CAM_EXPECT(a.value().stockHash == b.value().stockHash);
  // Fixed by the native build; the WebAssembly build of this test (machine_wasm_test) must give
  // the same bits (RFC 0010 section 7).
  std::printf("rotary replay stock hash %016llx\n", static_cast<unsigned long long>(a.value().stockHash));
  CAM_EXPECT(a.value().stockHash == 0x32d19985590a3b7full);
}

