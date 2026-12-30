// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
//
// V5 milestone M1 tests (RFC 0010 section 5): A/B/C words as joint positions on G0/G1, every
// option fail closed, every refused case, and a 3-axis machine unchanged. Expected joint values
// are hand-computed: degrees in the program, radians in Motion (deg * pi / 180, tolerance 1e-12).
#include <cmath>
#include <cstdio>
#include <cstring>
#include <map>
#include <numbers>
#include <string>

#include "engine/sim/interp/gcode_interpreter.h"
#include "engine/sim/interp/test_dialect.h"
#include "engine/testing/cam_test.h"

using namespace cam;
using namespace cam::sim;
using namespace cam::sim::testdialect;

namespace {

constexpr double kTol = 1e-12;
double rad(double deg) { return deg * std::numbers::pi / 180.0; }
bool contains(const std::string& s, const std::string& part) { return s.find(part) != std::string::npos; }

// A table-table B/C machine like the K1: B limited, C continuous, everything set.
InterpOptions bc(RotaryWrap cWrap = RotaryWrap::kShortestPath) {
  InterpOptions opt = haasTestOptions();
  opt.rotaryAxes["B"] = {RotaryInterpolation::kJointLinear, RotaryWrap::kNotContinuous};
  opt.rotaryAxes["C"] = {RotaryInterpolation::kJointLinear, cWrap};
  opt.rapidPath = RapidPath::kSynchronized;
  opt.rotaryFeedG94 = RotaryFeedG94::kCombinedDegMm;
  return opt;
}

void expectRefused(const std::string& prog, const InterpOptions& opt, RefusalKind kind, const std::string& part,
                   int line) {
  InterpFailure f;
  auto r = interpret(prog, opt, &f);
  CAM_ASSERT(!r.ok());
  CAM_EXPECT(f.kind == kind);
  CAM_EXPECT(contains(f.message, part));
  CAM_EXPECT(contains(f.message, "line " + std::to_string(line) + ":"));
  if (f.kind != kind || !contains(f.message, part)) std::printf("  got [%s] %s\n", refusalKindName(f.kind), f.message.c_str());
}

const char* kHead = "G90 G54 G0 X0. Y0. Z50.\nB0.\nC0.\n";  // lines 1-3: every axis known, one at a time

}  // namespace

// ---------------------------------------------------------------- 3-axis machine unchanged
CAM_TEST(Rotary, ThreeAxisMachineStillRefusesRotaryWords) {
  for (const char* w : {"A", "B", "C"}) {
    InterpFailure f;
    auto r = interpret(std::string("G0 ") + w + "1.\n", haasTestOptions(), &f);
    CAM_ASSERT(!r.ok());
    CAM_EXPECT(f.kind == RefusalKind::kUnsupportedWord);
    CAM_EXPECT(f.message == std::string("line 1: unsupported word '") + w + "'");
  }
}

CAM_TEST(Rotary, ThreeAxisMotionsHaveNoRotaryValues) {
  auto r = interpret("G0 X1. Y2. Z3.\nG1 X4. F100.\nM30\n", haasTestOptions());
  CAM_ASSERT(r.ok());
  for (const Motion& m : r.value().motions) {
    CAM_EXPECT(m.rotaryFrom.empty());
    CAM_EXPECT(m.rotaryTo.empty());
    CAM_EXPECT(m.rotaryWords.empty());
  }
}

CAM_TEST(Rotary, ThreeAxisKeepsPlainMessagesForFiveAxisCodes) {
  expectRefused("G254\n", haasTestOptions(), RefusalKind::kUnsupportedCode, "line 1: unsupported G code G254", 1);
  auto r = interpret("G254\n", haasTestOptions());
  CAM_EXPECT(r.error().message == "line 1: unsupported G code G254");
}

// ---------------------------------------------------------------- accepted motion
CAM_TEST(Rotary, RotaryOnlyRapidIndex) {
  // B-only rapid: one path whatever the rapid mode, so accepted with rapidPath unset.
  InterpOptions opt = bc();
  opt.rapidPath = RapidPath::kUnset;
  auto r = interpret("G0 B0.\nG0 B90.\nM30\n", opt);
  CAM_ASSERT(r.ok());
  const auto& ms = r.value().motions;
  CAM_ASSERT(ms.size() == 2);
  // First word: from not established.
  CAM_EXPECT(std::isnan(ms[0].rotaryFrom.at("B")));
  CAM_EXPECT_NEAR(ms[0].rotaryTo.at("B"), 0.0, kTol);
  CAM_EXPECT(std::isnan(ms[0].rotaryTo.at("C")));
  const Motion& m = ms[1];
  CAM_EXPECT(m.kind == MotionKind::kRapid);
  CAM_EXPECT(m.line == 2);
  CAM_EXPECT(m.rotaryWords == "B");
  CAM_EXPECT_NEAR(m.rotaryFrom.at("B"), 0.0, kTol);
  CAM_EXPECT_NEAR(m.rotaryTo.at("B"), rad(90.0), kTol);
  CAM_EXPECT(m.rotaryFrom.size() == 2 && m.rotaryTo.size() == 2);  // one entry per configured axis
  CAM_EXPECT(!m.xWord && !m.yWord && !m.zWord);
}

CAM_TEST(Rotary, CombinedRapidNeedsRapidPath) {
  InterpOptions opt = bc();
  opt.rapidPath = RapidPath::kUnset;
  expectRefused(std::string(kHead) + "G0 Z60. B30.\n", opt, RefusalKind::kNeedsMachineSetting, "rapid_path", 4);
  expectRefused(std::string(kHead) + "G0 B30. C10.\n", opt, RefusalKind::kNeedsMachineSetting, "rapid_path", 4);
  // An unchanged word does not move the axis: Z-only rapid with B repeated is fine.
  CAM_EXPECT(interpret(std::string(kHead) + "G0 Z60. B0.\nM30\n", opt).ok());
  for (RapidPath p : {RapidPath::kSynchronized, RapidPath::kIndependentAxes}) {
    opt.rapidPath = p;
    auto r = interpret(std::string(kHead) + "G0 Z60. B30. C10.\nM30\n", opt);
    CAM_ASSERT(r.ok());
    const Motion& m = r.value().motions.back();
    CAM_EXPECT(m.rotaryWords == "BC");
    CAM_EXPECT_NEAR(m.to.z, 60.0, kTol);
    CAM_EXPECT_NEAR(m.rotaryTo.at("B"), rad(30.0), kTol);
    CAM_EXPECT_NEAR(m.rotaryTo.at("C"), rad(10.0), kTol);
  }
}

CAM_TEST(Rotary, FeedMoveTurningAnAxis) {
  auto r = interpret(std::string(kHead) + "G1 X10. B15. F500.\nM30\n", bc());
  CAM_ASSERT(r.ok());
  const Motion& m = r.value().motions.back();
  CAM_EXPECT(m.kind == MotionKind::kLinear);
  CAM_EXPECT_NEAR(m.feed, 500.0, kTol);
  CAM_EXPECT_NEAR(m.to.x, 10.0, kTol);
  CAM_EXPECT_NEAR(m.rotaryFrom.at("B"), 0.0, kTol);
  CAM_EXPECT_NEAR(m.rotaryTo.at("B"), rad(15.0), kTol);
  CAM_EXPECT_NEAR(m.rotaryTo.at("C"), 0.0, kTol);
  // Modal: a following XYZ move carries the joint values unchanged.
  auto r2 = interpret(std::string(kHead) + "G1 B15. F500.\nX5.\nM30\n", bc());
  CAM_ASSERT(r2.ok());
  const Motion& n = r2.value().motions.back();
  CAM_EXPECT(n.rotaryWords.empty());
  CAM_EXPECT_NEAR(n.rotaryFrom.at("B"), rad(15.0), kTol);
  CAM_EXPECT_NEAR(n.rotaryTo.at("B"), rad(15.0), kTol);
}

CAM_TEST(Rotary, FeedMoveNeedsInterpolationAndFeedMeaning) {
  InterpOptions opt = bc();
  opt.rotaryAxes["B"].interpolation = RotaryInterpolation::kUnset;
  expectRefused(std::string(kHead) + "G1 B15. F500.\n", opt, RefusalKind::kNeedsMachineSetting,
                "rotary.B.interpolation", 4);
  // The unset axis does not matter when only C turns.
  CAM_EXPECT(interpret(std::string(kHead) + "G1 C15. F500.\nM30\n", opt).ok());
  // A rapid that turns B is fine without the interpolation (rapid path is a separate option).
  CAM_EXPECT(interpret(std::string(kHead) + "G0 B15.\nM30\n", opt).ok());
  opt = bc();
  opt.rotaryFeedG94 = RotaryFeedG94::kUnset;
  expectRefused(std::string(kHead) + "G1 X1. C15. F500.\n", opt, RefusalKind::kNeedsMachineSetting,
                "controller_profile.rotary_feed_g94", 4);
  // Rapids turning an axis and feed moves that do not are unaffected.
  CAM_EXPECT(interpret(std::string(kHead) + "G0 C15.\nG1 X5. F500.\nM30\n", opt).ok());
  opt.rotaryFeedG94 = RotaryFeedG94::kToolTip;
  CAM_EXPECT(interpret(std::string(kHead) + "G1 X1. C15. F500.\nM30\n", opt).ok());
}

CAM_TEST(Rotary, FeedMoveTurningAnAxisInInchIsRefused) {
  InterpOptions opt = bc();
  opt.allowInchPrograms = true;
  expectRefused(std::string(kHead) + "G20\nG1 B1. F10.\n", opt, RefusalKind::kCannotVerify, "inch mode", 5);
  // Degrees are not scaled by G20: a rapid index in inch mode is B in degrees.
  auto r = interpret(std::string(kHead) + "G20\nG0 B45.\nM30\n", opt);
  CAM_ASSERT(r.ok());
  CAM_EXPECT_NEAR(r.value().motions.back().rotaryTo.at("B"), rad(45.0), kTol);
}

CAM_TEST(Rotary, IncrementalOnLimitedAxis) {
  auto r = interpret(std::string(kHead) + "G91 G0 B10.\nB-25.5\nM30\n", bc());
  CAM_ASSERT(r.ok());
  const auto& ms = r.value().motions;
  CAM_EXPECT_NEAR(ms[3].rotaryTo.at("B"), rad(10.0), kTol);
  CAM_EXPECT_NEAR(ms[4].rotaryFrom.at("B"), rad(10.0), kTol);
  CAM_EXPECT_NEAR(ms[4].rotaryTo.at("B"), rad(-15.5), kTol);
  // G91 before the axis is known: not established.
  auto u = interpret("G91 G0 B10.\nM30\n", bc());
  CAM_ASSERT(u.ok());
  CAM_EXPECT(std::isnan(u.value().motions[0].rotaryTo.at("B")));
}

// ---------------------------------------------------------------- continuous-axis wrap
CAM_TEST(Rotary, ShortestPathUnwrapsTheJoint) {
  // 350 -> 10: +20 deg, reported 350 -> 370. Then 370 (=10) -> 300: -70 deg, 370 -> 300.
  auto r = interpret("G0 C350.\nC10.\nC300.\nM30\n", bc());
  CAM_ASSERT(r.ok());
  const auto& ms = r.value().motions;
  CAM_EXPECT_NEAR(ms[1].rotaryFrom.at("C"), rad(350.0), kTol);
  CAM_EXPECT_NEAR(ms[1].rotaryTo.at("C"), rad(370.0), kTol);
  CAM_EXPECT_NEAR(ms[2].rotaryTo.at("C"), rad(300.0), kTol);
  // Same angle again: no turn.
  auto s = interpret("G0 C90.\nC90.\nM30\n", bc());
  CAM_ASSERT(s.ok());
  CAM_EXPECT_NEAR(s.value().motions[1].rotaryTo.at("C"), rad(90.0), kTol);
}

CAM_TEST(Rotary, ShortestPathRefusals) {
  expectRefused("G0 C0.\nC180.\n", bc(), RefusalKind::kCannotVerify, "180 deg away", 2);
  expectRefused("G0 C360.\n", bc(), RefusalKind::kCannotVerify, "[0, 360)", 1);
  expectRefused("G0 C-10.\n", bc(), RefusalKind::kCannotVerify, "[0, 360)", 1);
  expectRefused("G0 C0.\nG91 C10.\n", bc(), RefusalKind::kCannotVerify, "G91 on a continuous axis", 2);
}

CAM_TEST(Rotary, SignedDirection) {
  // At 10: C-350. turns negative to 350 (-20); C+300. (written C300.) turns positive from 350 to
  // 300 (+310); C-0. turns negative from 300 to 0 (-300).
  auto r = interpret("G0 C10.\nC-350.\nC300.\nC-0.\nM30\n", bc(RotaryWrap::kSignedDirection));
  CAM_ASSERT(r.ok());
  const auto& ms = r.value().motions;
  CAM_EXPECT_NEAR(ms[1].rotaryTo.at("C"), rad(-10.0), kTol);
  CAM_EXPECT_NEAR(ms[2].rotaryTo.at("C"), rad(300.0), kTol);
  CAM_EXPECT_NEAR(ms[3].rotaryTo.at("C"), rad(0.0), kTol);
  expectRefused("G0 C90.\nC90.\n", bc(RotaryWrap::kSignedDirection), RefusalKind::kCannotVerify,
                "full revolution", 2);
  expectRefused("G0 C400.\n", bc(RotaryWrap::kSignedDirection), RefusalKind::kCannotVerify, "[0, 360)", 1);
}

CAM_TEST(Rotary, UnwoundIsMultiTurn) {
  auto r = interpret("G0 C0.\nC720.5\nG91 C-1.5\nM30\n", bc(RotaryWrap::kUnwound));
  CAM_ASSERT(r.ok());
  const auto& ms = r.value().motions;
  CAM_EXPECT_NEAR(ms[1].rotaryTo.at("C"), rad(720.5), kTol);
  CAM_EXPECT_NEAR(ms[2].rotaryTo.at("C"), rad(719.0), kTol);
}

CAM_TEST(Rotary, WrapUnsetRefusesEveryWord) {
  InterpOptions opt = bc(RotaryWrap::kUnset);
  expectRefused("G0 C10.\n", opt, RefusalKind::kNeedsMachineSetting, "rotary.C.wrap", 1);
  // Moves that do not name C are unaffected.
  CAM_EXPECT(interpret("G0 X1. B5.\nM30\n", opt).ok());
}

// ---------------------------------------------------------------- refused cases
CAM_TEST(Rotary, AddressTheMachineDoesNotHave) {
  expectRefused("G0 A10.\n", bc(), RefusalKind::kUnsupportedWord, "unsupported word 'A'", 1);
}

CAM_TEST(Rotary, BadRotaryAxesKey) {
  InterpOptions opt = haasTestOptions();
  opt.rotaryAxes["D"] = {};
  InterpFailure f;
  auto r = interpret("M30\n", opt, &f);
  CAM_ASSERT(!r.ok());
  CAM_EXPECT(contains(f.message, "'D' is not a rotary address"));
}

CAM_TEST(Rotary, WordWithoutDecimalPoint) {
  expectRefused("G0 B90\n", bc(), RefusalKind::kCannotVerify, "0.001 deg", 1);
  CAM_EXPECT(interpret("G0 B0\nM30\n", bc()).ok());  // zero is zero either way
}

CAM_TEST(Rotary, RotaryWordsOutsidePlainG0G1) {
  const std::string h = kHead;
  expectRefused(h + "G2 X10. Y0. I5. J0. B10. F100.\n", bc(), RefusalKind::kCannotVerify, "rotary helix", 4);
  expectRefused(h + "G1 X1. F100.\nG3 X0. Y0. R5. C10.\n", bc(), RefusalKind::kCannotVerify, "G3 arc", 5);
  expectRefused(h + "G81 X1. Y1. Z-5. R2. B10. F100.\n", bc(), RefusalKind::kCannotVerify, "canned cycle", 4);
  expectRefused(h + "G81 X1. Y1. Z-5. R2. F100.\nB10.\n", bc(), RefusalKind::kCannotVerify, "canned cycle", 5);
  expectRefused(h + "G28 G91 Z0. B0.\n", bc(), RefusalKind::kCannotVerify, "with G28", 4);
  InterpOptions g53 = bc();
  g53.allowMachineCoordinateMoves = true;
  expectRefused(h + "G53 B0.\n", g53, RefusalKind::kCannotVerify, "with G53", 4);
  expectRefused(h + "G04 P1. B10.\n", bc(), RefusalKind::kCannotVerify, "with G04", 4);
  InterpOptions off = bc();
  off.allowOffsetChanges = true;
  expectRefused(h + "G10 L2 P1 X0. B10.\n", off, RefusalKind::kCannotVerify, "with G10", 4);
  expectRefused(h + "G80 B10.\n", bc(), RefusalKind::kCannotVerify, "no G0/G1 motion mode", 4);
  expectRefused(h + "T1 M06 B10.\n", bc(), RefusalKind::kCannotVerify, "M06 in a block with motion", 4);
  expectRefused(h + "G187 P1 B10.\n", bc(), RefusalKind::kCannotVerify, "G187 in a block with motion", 4);
  // Cutter compensation: rotary word on the start-up block and while comp is active.
  InterpOptions comp = bc();
  comp.dialect = haasTestDialect({{"d_offset_measure", setting("diameter")},
                                  {"comp_startup", setting("type_a")},
                                  {"comp_style", setting("fanuc")}});
  comp.dOffsets = {{1, 10.0}};
  expectRefused(h + "G41 D1 G1 X10. B5. F100.\n", comp, RefusalKind::kCannotVerify, "cutter compensation", 4);
  expectRefused(h + "G41 D1 G1 X10. F100.\nY10. C5.\n", comp, RefusalKind::kCannotVerify, "cutter compensation", 5);
}

CAM_TEST(Rotary, BareG28OnRotaryMachine) {
  expectRefused(std::string(kHead) + "G28\n", bc(), RefusalKind::kCannotVerify, "rotary axes", 4);
  CAM_EXPECT(interpret(std::string(kHead) + "G28 G91 Z0.\nM30\n", bc()).ok());
}

CAM_TEST(Rotary, LaterMilestoneCodesNameTheirOption) {
  struct Case { const char* code; const char* option; };
  for (const Case& c : {Case{"G254", "dynamic_work_offset"}, Case{"G255", "dynamic_work_offset"},
                        Case{"G93", "inverse_time"}, Case{"G234", "controller_profile.tcpc"},
                        Case{"G43.4 H1", "controller_profile.tcpc"}, Case{"G43.5 H1", "controller_profile.tcpc"},
                        Case{"G68.2", "tilted-plane"}, Case{"G53.1", "tilted-plane"}}) {
    expectRefused(std::string(c.code) + "\n", bc(), RefusalKind::kUnsupportedCode, c.option, 1);
  }
}

// ---------------------------------------------------------------- determinism of the stream
namespace {
// Bitwise map equality (NaN entries compare equal to NaN with the same bits).
bool sameBits(const std::map<std::string, double>& x, const std::map<std::string, double>& y) {
  if (x.size() != y.size()) return false;
  for (auto i = x.begin(), j = y.begin(); i != x.end(); ++i, ++j)
    if (i->first != j->first || std::memcmp(&i->second, &j->second, sizeof(double)) != 0) return false;
  return true;
}
}  // namespace

CAM_TEST(Rotary, SameProgramSameBits) {
  const std::string prog = std::string(kHead) + "G0 C350.\nC10.3\nG1 B12.345 C20.1 X3. F400.\nG0 C300.7\nM30\n";
  auto a = interpret(prog, bc());
  auto b = interpret(prog, bc());
  CAM_ASSERT(a.ok() && b.ok());
  CAM_ASSERT(a.value().motions.size() == b.value().motions.size());
  for (std::size_t i = 0; i < a.value().motions.size(); ++i) {
    CAM_EXPECT(sameBits(a.value().motions[i].rotaryFrom, b.value().motions[i].rotaryFrom));
    CAM_EXPECT(sameBits(a.value().motions[i].rotaryTo, b.value().motions[i].rotaryTo));
  }
}

// ---------------------------------------------------------------- start position (V13)
CAM_TEST(Rotary, RotaryStartResolvesTheFirstContinuousWord) {
  // C starts at 350 deg: the first absolute C10. turns +20 deg the short way (unwound 370).
  InterpOptions opt = bc();
  opt.rotaryStart = {{"B", rad(0.0)}, {"C", rad(350.0)}};
  auto r = interpret("G0 C10.\nM30\n", opt);
  CAM_ASSERT(r.ok());
  const Motion& m = r.value().motions.at(0);
  CAM_EXPECT_NEAR(m.rotaryFrom.at("B"), 0.0, kTol);
  CAM_EXPECT_NEAR(m.rotaryFrom.at("C"), rad(350.0), 1e-9);
  CAM_EXPECT_NEAR(m.rotaryTo.at("C"), rad(370.0), 1e-9);
}

CAM_TEST(Rotary, RotaryStartRefusesUnknownAxesAndNonFiniteValues) {
  InterpOptions opt = bc();
  for (const auto& start : {std::map<std::string, double>{{"A", 0.0}}, std::map<std::string, double>{{"C", NAN}}}) {
    opt.rotaryStart = start;
    InterpFailure f;
    auto r = interpret("G0 C10.\n", opt, &f);
    CAM_ASSERT(!r.ok());
    CAM_EXPECT(f.kind == RefusalKind::kNeedsMachineSetting);
    CAM_EXPECT(contains(f.message, "InterpOptions::rotaryStart"));
  }
}
