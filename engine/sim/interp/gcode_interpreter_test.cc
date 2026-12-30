// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
#include <cmath>

#include "engine/fixtures/fixtures.h"
#include "engine/sim/interp/gcode_interpreter.h"
#include "engine/sim/interp/test_dialect.h"
#include "engine/testing/cam_test.h"
#include "engine/testing/data_file.h"

using namespace cam;
using namespace cam::sim;
using namespace cam::sim::testdialect;

namespace {

bool sameKnown(Vec3 a, Vec3 b, double tol = 1e-9) {
  auto eq = [&](double x, double y) { return std::isnan(x) || std::isnan(y) || std::fabs(x - y) <= tol; };
  return eq(a.x, b.x) && eq(a.y, b.y) && eq(a.z, b.z);
}

struct FeedMove {
  Vec3 to;
  bool arc;
  Vec3 center;
  bool ccw;
  double feed;
};

std::vector<FeedMove> feedMovesOf(const cldata::Stream& s) {
  std::vector<FeedMove> out;
  for (const auto& r : s) {
    if (const auto* l = std::get_if<cldata::Linear>(&r)) out.push_back({l->to, false, {}, false, l->feed});
    if (const auto* c = std::get_if<cldata::Circular>(&r)) out.push_back({c->to, true, c->center, c->ccw, c->feed});
  }
  return out;
}

}  // namespace

CAM_TEST(GcodeInterpreter, SimpleContourMatchesCLDataFixture) {
  const std::string prog = ::cam::testing::readDataFile("fixtures/gcode/haas_simple_contour.nc");
  CAM_ASSERT(!prog.empty());
  auto r = interpret(prog, haasTestOptions());
  CAM_ASSERT(r.ok());
  CAM_EXPECT(r.value().reachedEnd);
  CAM_EXPECT(r.value().programNumber == "1001");
  std::vector<Motion> feeds;
  for (const auto& m : r.value().motions)
    if (m.kind == MotionKind::kLinear || m.kind == MotionKind::kArc) feeds.push_back(m);
  const auto expected = feedMovesOf(fixtures::clSimpleContour());
  CAM_ASSERT(feeds.size() == expected.size());
  for (std::size_t i = 0; i < feeds.size(); ++i) {
    CAM_EXPECT(sameKnown(feeds[i].to, expected[i].to));
    CAM_EXPECT((feeds[i].kind == MotionKind::kArc) == expected[i].arc);
    CAM_EXPECT_NEAR(feeds[i].feed, expected[i].feed, 1e-9);
    if (expected[i].arc) {
      CAM_EXPECT(sameKnown(feeds[i].center, expected[i].center));
      CAM_EXPECT(feeds[i].ccw == expected[i].ccw);
    }
  }
  // Spindle and tool state reach the cutting moves.
  CAM_EXPECT(feeds.front().tool == 1 && feeds.front().spindleOn && feeds.front().spindleRpm == 9549.0);
  // The program ends with a G28 Z return; Z becomes unknown afterwards.
  CAM_EXPECT(r.value().motions.back().kind == MotionKind::kHome);
  CAM_EXPECT(std::isnan(r.value().motions.back().to.z));
}

CAM_TEST(GcodeInterpreter, PeckDrillMatchesCLDataCycle) {
  const std::string prog = ::cam::testing::readDataFile("fixtures/gcode/haas_peck_drill.nc");
  CAM_ASSERT(!prog.empty());
  InterpOptions opt = haasTestOptions({{"g83_clearance", setting(1.0)}});
  auto r = interpret(prog, opt);
  CAM_ASSERT(r.ok());
  const cldata::Stream s = fixtures::clDrillCycle();
  const auto& cyc = std::get<cldata::Cycle>(s[6]);
  // Every hole: deepest feed reaches the cycle bottom at the hole position.
  std::vector<Vec2> bottoms;
  for (const auto& m : r.value().motions)
    if (m.fromCycle && m.kind == MotionKind::kLinear && std::fabs(m.to.z - cyc.bottomZ) < 1e-9)
      bottoms.push_back(xy(m.to));
  CAM_ASSERT(bottoms.size() == cyc.points.size());
  for (std::size_t i = 0; i < bottoms.size(); ++i) CAM_EXPECT(nearlyEqual(bottoms[i], cyc.points[i], 1e-9));
  // Pecks of Q=3 from R=2 to Z=-18: 7 feed moves per hole (2 -> -1 -> ... -> -16 -> -18).
  int feedsFirstHole = 0;
  for (const auto& m : r.value().motions)
    if (m.fromCycle && m.kind == MotionKind::kLinear && m.to.x == 15.0 && m.to.y == 15.0) ++feedsFirstHole;
  CAM_EXPECT(feedsFirstHole == 7);
  // G99: never retracts above R between holes; no cycle motion goes below Z or into air below R
  // without feed.
  for (const auto& m : r.value().motions) {
    if (!m.fromCycle) continue;
    CAM_EXPECT(m.to.z >= cyc.bottomZ - 1e-9);
    if (m.kind == MotionKind::kRapid) CAM_EXPECT(m.to.z <= 25.0 + 1e-9);
    if (m.kind == MotionKind::kLinear) CAM_EXPECT(m.feed == cyc.feed);
  }
}

CAM_TEST(GcodeInterpreter, InchAndIncremental) {
  InterpOptions inch = haasTestOptions();
  inch.allowInchPrograms = true;
  auto r = interpret("G20 G90 G0 X1. Y0. Z0.5\nG91 G1 X1. F10.\nM30\n", inch);
  CAM_ASSERT(r.ok());
  const auto& m = r.value().motions;
  CAM_ASSERT(m.size() == 2);
  CAM_EXPECT(nearlyEqual(m[0].to, Vec3{25.4, 0, 12.7}, 1e-12));
  CAM_EXPECT(nearlyEqual(m[1].to, Vec3{50.8, 0, 12.7}, 1e-12));
  CAM_EXPECT_NEAR(m[1].feed, 254.0, 1e-12);
}

// Inch control (Haas Setting 9 = INCH, the shop's control): the program starts in inch, G20 is
// accepted, and G21 is refused with its line. Option values stay in mm.
CAM_TEST(GcodeInterpreter, InchControl) {
  InterpOptions opt = haasTestOptions({{"power_up_units", setting("inch")}});
  auto r = interpret("G90 G0 X1. Y2. Z0.5\nG20 G1 X2. F10.\nG2 X3. Y2. I0.5 J0. F20.\nM30\n", opt);
  CAM_ASSERT(r.ok());
  const auto& m = r.value().motions;
  CAM_ASSERT(m.size() == 3);
  CAM_EXPECT(nearlyEqual(m[0].to, Vec3{25.4, 50.8, 12.7}, 1e-12));
  CAM_EXPECT(nearlyEqual(m[1].to, Vec3{50.8, 50.8, 12.7}, 1e-12));
  CAM_EXPECT_NEAR(m[1].feed, 254.0, 1e-12);
  CAM_EXPECT(nearlyEqual(m[2].center, Vec3{63.5, 50.8, 12.7}, 1e-12));
  CAM_EXPECT_NEAR(m[2].feed, 508.0, 1e-12);

  auto g21 = interpret("G90 G0 X1. Y0. Z0.5\nG21\nG0 X10.\nM30\n", opt);
  CAM_ASSERT(!g21.ok());
  CAM_EXPECT(g21.error().message.find("line 2") != std::string::npos);
  CAM_EXPECT(g21.error().message.find("G21 (mm) on a control set up in inch") != std::string::npos);
}

// Fail closed: the parser refuses a word the interpreter does not read, with its line, instead of
// dropping it (an A word on the shop's 3-axis machine, Settings 30/78 OFF).
CAM_TEST(GcodeInterpreter, UnreadWordsAreRefused) {
  for (const char* word : {"A90.", "B45.", "C10.", "U1.", "W2.", "E1."}) {
    auto r = interpret(std::string("G90 G0 X0. Y0. Z10.\nG0 ") + word + "\nM30\n", haasTestOptions());
    CAM_ASSERT(!r.ok());
    CAM_EXPECT(r.error().message.find("line 2") != std::string::npos);
    CAM_EXPECT(r.error().message.find("unsupported word") != std::string::npos);
  }
}

// Haas Setting 52: G83's chip-clearing retracts go above R by the setting; the final retract to R
// (G99) does not.
CAM_TEST(GcodeInterpreter, PeckRetractAboveR) {
  InterpOptions opt = haasTestOptions({{"g83_clearance", setting(0.254)}, {"g83_retract_above_r", setting(0.12954)}});
  auto r = interpret("G90 G0 X0. Y0. Z10.\nG99 G83 Z-6. R2. Q3. F100.\nG80\nM30\n", opt);
  CAM_ASSERT(r.ok());
  std::vector<double> rapidZ;
  for (const auto& m : r.value().motions)
    if (m.fromCycle && m.kind == MotionKind::kRapid) rapidZ.push_back(m.to.z);
  // Already over the hole at Z10: down to R2, then pecks 2 -> -1 -> -4 -> -6: clear to R + 0.12954 and back
  // to 0.254 above the last depth twice, then the G99 retract to R.
  const std::vector<double> want = {2.0, 2.12954, -0.746, 2.12954, -3.746, 2.0};
  CAM_ASSERT(rapidZ.size() == want.size());
  for (std::size_t i = 0; i < want.size(); ++i) CAM_EXPECT_NEAR(rapidZ[i], want[i], 1e-12);
}

// Fail closed (hsim F17): by default G20 is refused with its line, because on a control set up in
// mm the offsets would be read in different units than the program.
CAM_TEST(GcodeInterpreter, InchRefusedByDefault) {
  auto r = interpret("G90 G17\nG20\nG0 X1. Y0. Z0.5\nM30\n", haasTestOptions());
  CAM_ASSERT(!r.ok());
  CAM_EXPECT(r.error().message.find("line 2") != std::string::npos);
  CAM_EXPECT(r.error().message.find("G20") != std::string::npos);
  auto g21 = interpret("G90 G17 G21\nG0 X1. Y0. Z0.5\nM30\n", haasTestOptions());
  CAM_EXPECT(g21.ok());
}

// Fail closed (hsim F16): a centre word along the plane normal, or R together with I/J/K, stops
// the run with the line instead of being ignored.
CAM_TEST(GcodeInterpreter, ArcCentreWordsMustMatchThePlane) {
  auto g18j = interpret("G90 G18 G0 X10. Y0. Z0.\nG2 X0. Z10. I-10. J5. F100\nM30\n", haasTestOptions());
  CAM_ASSERT(!g18j.ok());
  CAM_EXPECT(g18j.error().message.find("line 2") != std::string::npos);
  CAM_EXPECT(g18j.error().message.find("J is not a centre word") != std::string::npos);
  auto g17k = interpret("G90 G17 G0 X10. Y0. Z0.\nG3 X0. Y10. I-10. K1. F100\nM30\n", haasTestOptions());
  CAM_EXPECT(!g17k.ok());
  auto g19i = interpret("G90 G19 G0 X0. Y10. Z0.\nG3 Y0. Z10. J-10. I1. F100\nM30\n", haasTestOptions());
  CAM_EXPECT(!g19i.ok());
  auto both = interpret("G90 G17 G0 X10. Y0. Z0.\nG3 X0. Y10. R10. I-10. F100\nM30\n", haasTestOptions());
  CAM_ASSERT(!both.ok());
  CAM_EXPECT(both.error().message.find("both R and I/J/K") != std::string::npos);
  // The right words for each plane still work.
  CAM_EXPECT(interpret("G90 G17 G0 X10. Y0. Z0.\nG3 X0. Y10. I-10. J0. F100\nM30\n", haasTestOptions()).ok());
  CAM_EXPECT(interpret("G90 G18 G0 X10. Y0. Z0.\nG3 X0. Z10. I-10. K0. F100\nM30\n", haasTestOptions()).ok());
  CAM_EXPECT(interpret("G90 G19 G0 X0. Y10. Z0.\nG3 Y0. Z10. J-10. K0. F100\nM30\n", haasTestOptions()).ok());
}

CAM_TEST(GcodeInterpreter, RFormatArcs) {
  // Quarter circle radius 10 from (10,0) to (0,10), CCW, center (0,0).
  auto r = interpret("G90 G17 G0 X10. Y0. Z0.\nG3 X0. Y10. R10. F100\nM30\n", haasTestOptions());
  CAM_ASSERT(r.ok());
  const auto& a = r.value().motions.back();
  CAM_EXPECT(a.kind == MotionKind::kArc && a.ccw);
  CAM_EXPECT(nearlyEqual(a.center, Vec3{0, 0, 0}, 1e-9));
  // Same endpoints, R negative selects the long (270 degree) arc: center (10,10).
  auto r2 = interpret("G90 G17 G0 X10. Y0. Z0.\nG3 X0. Y10. R-10. F100\nM30\n", haasTestOptions());
  CAM_ASSERT(r2.ok());
  CAM_EXPECT(nearlyEqual(r2.value().motions.back().center, Vec3{10, 10, 0}, 1e-9));
}

CAM_TEST(GcodeInterpreter, HelixInXY) {
  auto r = interpret("G90 G0 X4. Y0. Z1.\nG3 X4. Y0. Z-2. I-4. J0. F500\nM30\n", haasTestOptions());
  CAM_ASSERT(r.ok());
  const auto& a = r.value().motions.back();
  CAM_EXPECT(a.kind == MotionKind::kArc);
  CAM_EXPECT(nearlyEqual(a.to, Vec3{4, 0, -2}, 1e-12));
  CAM_EXPECT(nearlyEqual(xy(a.center), Vec2{0, 0}, 1e-12));
}

CAM_TEST(GcodeInterpreter, ErrorsCarryLineNumbers) {
  auto unknownG = interpret("G90\nG187\n", haasTestOptions());
  CAM_EXPECT(!unknownG.ok() && unknownG.error().message.find("line 2") != std::string::npos);
  auto badArc = interpret("G0 X0. Y0. Z0.\nG2 X10. Y0. I3. J0. F100\n", haasTestOptions());
  CAM_EXPECT(!badArc.ok() && badArc.error().message.find("radius mismatch") != std::string::npos);
  auto unknownStart = interpret("G2 X10. Y0. I5. J0. F100\n", haasTestOptions());
  CAM_EXPECT(!unknownStart.ok());
  auto comp = interpret("G41 D1 G1 X1. F100\n", haasTestOptions());
  CAM_EXPECT(!comp.ok() && comp.error().message.find("compensation") != std::string::npos);
  auto noFeed = interpret("G0 X0. Y0. Z0.\nG1 X5.\n", haasTestOptions());
  CAM_EXPECT(!noFeed.ok());
  auto badWord = interpret("G0 X0. E5\n", haasTestOptions());
  CAM_EXPECT(!badWord.ok());
  auto twice = interpret("G0 X1. X2.\n", haasTestOptions());
  CAM_EXPECT(!twice.ok());
  auto peckNoQ = interpret("G0 X0. Y0. Z10.\nG83 X0. Y0. Z-5. R1. F100\n", haasTestOptions());
  CAM_EXPECT(!peckNoQ.ok());
}

CAM_TEST(GcodeInterpreter, CommentsBlockDeleteAndEnd) {
  auto r = interpret("%\n(header)\nG0 X1. Y1. Z1. ; trailing\n/G0 X99.\nM30\nG0 X5.\n%\n", haasTestOptions());
  CAM_ASSERT(r.ok());
  CAM_EXPECT(r.value().motions.size() == 1);   // block-deleted line and lines after M30 ignored
  CAM_EXPECT(r.value().reachedEnd);
  auto noEnd = interpret("G0 X1. Y1. Z1.\n", haasTestOptions());
  CAM_ASSERT(noEnd.ok());
  CAM_EXPECT(!noEnd.value().warnings.empty());
}

CAM_TEST(GcodeInterpreter, ChipBreakAndTapCycles) {
  InterpOptions opt = haasTestOptions({{"g73_retract", setting(0.5)}});
  auto r = interpret("G90 G0 X0. Y0. Z10.\nG98 G73 X0. Y0. Z-4. R1. Q2. F100\nG80\nM30\n", opt);
  CAM_ASSERT(r.ok());
  int feeds = 0;
  double minZ = 1e9, lastZ = 0;
  for (const auto& m : r.value().motions) {
    if (m.kind == MotionKind::kLinear) ++feeds;
    minZ = std::min(minZ, m.to.z);
    lastZ = m.to.z;
  }
  CAM_EXPECT(feeds == 3);        // 1 -> -1 -> -3 -> -4
  CAM_EXPECT_NEAR(minZ, -4.0, 1e-12);
  CAM_EXPECT_NEAR(lastZ, 10.0, 1e-12);  // G98 returns to the initial level
  auto tap = interpret("G90 G0 X0. Y0. Z10.\nS500 M3\nG99 G84 X0. Y0. Z-8. R2. F625\nG80\nM30\n", haasTestOptions());
  CAM_ASSERT(tap.ok());
  const auto& mv = tap.value().motions;
  CAM_EXPECT(mv.back().kind == MotionKind::kLinear || mv.back().to.z == 2.0);
  CAM_EXPECT_NEAR(mv.back().to.z, 2.0, 1e-12);  // G99: ends at R
}
