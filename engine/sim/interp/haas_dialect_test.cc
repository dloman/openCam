// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
//
// V6 tests: subprograms (M97/M98/M99) and cutter compensation (G41/G42/G40). Every expected tool
// centre below was computed by hand from the programmed contour and the comp radius; the working
// is in the comments. Tolerance 1e-9 mm unless stated.
#include <cmath>
#include <string>
#include <vector>

#include "engine/sim/interp/gcode_interpreter.h"
#include "engine/testing/cam_test.h"
#include "engine/testing/data_file.h"

using namespace cam;
using namespace cam::sim;

namespace {

const double kS2 = std::sqrt(2.0);

bool contains(const std::string& s, const std::string& part) { return s.find(part) != std::string::npos; }

InterpOptions compOptions(CompStartup startup, double d1Diameter = 10.0) {
  InterpOptions opt;
  opt.dOffsetMeasure = DOffsetMeasure::kDiameter;
  opt.compStartup = startup;
  opt.dOffsets = {{1, d1Diameter}};
  return opt;
}

struct Expect {
  int line;
  MotionKind kind;
  Vec3 to;
  Vec3 center = {};  // arcs only (XY checked)
  bool ccw = false;
};

std::vector<Motion> compensated(const InterpResult& r) {
  std::vector<Motion> out;
  for (const auto& m : r.motions)
    if (m.cutterComp) out.push_back(m);
  return out;
}

// Checks motions against the expected list and that each starts where the previous ended.
void expectPath(const std::vector<Motion>& got, const std::vector<Expect>& want, Vec3 start, double tol = 1e-9) {
  CAM_ASSERT(got.size() == want.size());
  Vec3 at = start;
  for (std::size_t i = 0; i < want.size(); ++i) {
    CAM_EXPECT(got[i].line == want[i].line);
    CAM_EXPECT(got[i].kind == want[i].kind);
    CAM_EXPECT(nearlyEqual(got[i].from, at, tol));
    CAM_EXPECT(nearlyEqual(got[i].to, want[i].to, tol));
    if (want[i].kind == MotionKind::kArc) {
      CAM_EXPECT(nearlyEqual(xy(got[i].center), xy(want[i].center), tol));
      CAM_EXPECT(got[i].ccw == want[i].ccw);
      CAM_EXPECT_NEAR(distance(xy(got[i].from), xy(got[i].center)), distance(xy(got[i].to), xy(got[i].center)), tol);
    }
    at = got[i].to;
  }
}

}  // namespace

// ---------------------------------------------------------------- cutter compensation

// O00101: 40 x 40 square, climb (CW, G41) with a 10 mm tool, r = 5. Outside corners of 90
// degrees go to the intersection of the offset lines: x = -5, y = 45, x = 45, y = -5.
// Type A start-up: perpendicular to the first contour line (+Y) at (0,0): (-5, 0).
// Type A cancel: perpendicular to the last line (-X) at (0,0): (0, -5).
CAM_TEST(CutterComp, SquareProfileTypeA) {
  const std::string prog = ::cam::testing::readDataFile("fixtures/gcode/haas_corpus/O00101_profile_g41.nc");
  CAM_ASSERT(!prog.empty());
  auto r = interpret(prog, compOptions(CompStartup::kTypeA));
  CAM_ASSERT(r.ok());
  CAM_EXPECT(r.value().reachedEnd);
  const auto got = compensated(r.value());
  expectPath(got,
             {{11, MotionKind::kLinear, {-5, 0, -2}},
              {12, MotionKind::kLinear, {-5, 45, -2}},
              {13, MotionKind::kLinear, {45, 45, -2}},
              {14, MotionKind::kLinear, {45, -5, -2}},
              {15, MotionKind::kLinear, {0, -5, -2}},
              {16, MotionKind::kLinear, {-10, -10, -2}}},
             {-10, -10, -2});
  CAM_ASSERT(got.size() == 6);
  CAM_EXPECT(nearlyEqual(got[1].programmedTo, Vec3{0, 40, -2}, 1e-12));
  CAM_EXPECT(got[1].program.empty());
  // After G40 the motions are no longer compensated.
  CAM_EXPECT(!r.value().motions.back().cutterComp);
}

// Same program, Type B. Start-up line (-10,-10)->(0,0) turns +45 degrees into +Y: an inside
// corner for G41, so the tool goes to the intersection of the offset start-up line
// y = x + 5*sqrt(2) with x = -5: (-5, 5*sqrt(2) - 5). Cancel: last line -X then the lead-out
// direction (-1,-1)/sqrt(2), again inside: y = -5 meets y = x - 5*sqrt(2) at (5*sqrt(2) - 5, -5).
CAM_TEST(CutterComp, SquareProfileTypeB) {
  const std::string prog = ::cam::testing::readDataFile("fixtures/gcode/haas_corpus/O00101_profile_g41.nc");
  CAM_ASSERT(!prog.empty());
  auto r = interpret(prog, compOptions(CompStartup::kTypeB));
  CAM_ASSERT(r.ok());
  expectPath(compensated(r.value()),
             {{11, MotionKind::kLinear, {-5, 5 * kS2 - 5, -2}},
              {12, MotionKind::kLinear, {-5, 45, -2}},
              {13, MotionKind::kLinear, {45, 45, -2}},
              {14, MotionKind::kLinear, {45, -5, -2}},
              {15, MotionKind::kLinear, {5 * kS2 - 5, -5, -2}},
              {16, MotionKind::kLinear, {-10, -10, -2}}},
             {-10, -10, -2}, 1e-9);
}

// Type B start-up around an outside corner of 45 degrees: start-up direction (-1,1)/sqrt(2)
// into +Y. The tool goes perpendicular to the start-up line at its end,
// (0,0) + 5*(-1,-1)/sqrt(2), then perpendicular to the first contour line, (-5,0).
// Cancel from +X into (1,-1)/sqrt(2) (outside, 45 degrees): perpendicular to the last line at
// (40,40) -> (40,45), then perpendicular to the lead-out line -> (40,40) + 5*(1,1)/sqrt(2),
// then to the programmed end (50,30).
CAM_TEST(CutterComp, TypeBStartupAndCancelOutsideCorner) {
  const char* prog =
      "G90 G17 G21 G0 X10 Y-10 Z-2\n"   // 1
      "G41 D1 G1 X0 Y0 F300\n"         // 2
      "Y40\n"                          // 3
      "X40\n"                          // 4
      "G40 X50 Y30\n"                  // 5
      "M30\n";
  const double h = 5 / kS2;
  auto b = interpret(prog, compOptions(CompStartup::kTypeB));
  CAM_ASSERT(b.ok());
  expectPath(compensated(b.value()),
             {{2, MotionKind::kLinear, {-h, -h, -2}},
              {2, MotionKind::kLinear, {-5, 0, -2}},
              {3, MotionKind::kLinear, {-5, 45, -2}},
              {4, MotionKind::kLinear, {40, 45, -2}},
              {5, MotionKind::kLinear, {40 + h, 40 + h, -2}},
              {5, MotionKind::kLinear, {50, 30, -2}}},
             {10, -10, -2});
  // Type A for comparison: straight to (-5,0); leaves from (40,45) straight to (50,30).
  auto a = interpret(prog, compOptions(CompStartup::kTypeA));
  CAM_ASSERT(a.ok());
  expectPath(compensated(a.value()),
             {{2, MotionKind::kLinear, {-5, 0, -2}},
              {3, MotionKind::kLinear, {-5, 45, -2}},
              {4, MotionKind::kLinear, {40, 45, -2}},
              {5, MotionKind::kLinear, {50, 30, -2}}},
             {10, -10, -2});
}

// G42 (tool right), +X then a 135 degree turn to (-1,1)/sqrt(2): an outside corner sharper than
// 90 degrees. The offset lines are extended by r past the corner: (40,-5) + 5*(1,0) = (45,-5) and
// (40,0) + 5*(1,1)/sqrt(2) - 5*(-1,1)/sqrt(2) = (40 + 5*sqrt(2), 0), joined by a straight move.
// G40 Type A: perpendicular to the last line at (0,40): (5/sqrt(2), 40 + 5/sqrt(2)).
CAM_TEST(CutterComp, SharpOutsideCornerExtendsByRadius) {
  const char* prog =
      "G90 G17 G21 G0 X0 Y-10 Z-2\n"   // 1
      "G42 D1 G1 X0 Y0 F300\n"         // 2
      "X40\n"                          // 3
      "X0 Y40\n"                       // 4
      "G40 X-10 Y40\n"                 // 5
      "M30\n";
  const double h = 5 / kS2;
  auto r = interpret(prog, compOptions(CompStartup::kTypeA));
  CAM_ASSERT(r.ok());
  expectPath(compensated(r.value()),
             {{2, MotionKind::kLinear, {0, -5, -2}},
              {3, MotionKind::kLinear, {45, -5, -2}},
              {3, MotionKind::kLinear, {40 + 5 * kS2, 0, -2}},
              {4, MotionKind::kLinear, {h, 40 + h, -2}},
              {5, MotionKind::kLinear, {-10, 40, -2}}},
             {0, -10, -2});
}

// Rectangle 60 x 40 with R5 corners, CW, G41, r = 5: outside, every corner tangent, so the tool
// follows lines offset by 5 and corner arcs of radius 10 about the same centres.
CAM_TEST(CutterComp, RectangleWithArcCornersOutside) {
  const char* prog =
      "G90 G17 G21 G0 X-10 Y-5 Z-2\n"  // 1
      "G41 D1 G1 X0 Y5 F300\n"         // 2
      "Y35\n"                          // 3
      "G2 X5 Y40 I5 J0\n"              // 4
      "G1 X55\n"                       // 5
      "G2 X60 Y35 I0 J-5\n"            // 6
      "G1 Y5\n"                        // 7
      "G2 X55 Y0 I-5 J0\n"             // 8
      "G1 X5\n"                        // 9
      "G2 X0 Y5 I0 J5\n"               // 10
      "G40 G1 X-10 Y-5\n"              // 11
      "M30\n";
  auto r = interpret(prog, compOptions(CompStartup::kTypeA));
  CAM_ASSERT(r.ok());
  expectPath(compensated(r.value()),
             {{2, MotionKind::kLinear, {-5, 5, -2}},
              {3, MotionKind::kLinear, {-5, 35, -2}},
              {4, MotionKind::kArc, {5, 45, -2}, {5, 35, 0}, false},
              {5, MotionKind::kLinear, {55, 45, -2}},
              {6, MotionKind::kArc, {65, 35, -2}, {55, 35, 0}, false},
              {7, MotionKind::kLinear, {65, 5, -2}},
              {8, MotionKind::kArc, {55, -5, -2}, {55, 5, 0}, false},
              {9, MotionKind::kLinear, {5, -5, -2}},
              {10, MotionKind::kArc, {-5, 5, -2}, {5, 5, 0}, false},
              {11, MotionKind::kLinear, {-10, -5, -2}}},
             {-10, -5, -2});
}

// Line then a non-tangent CCW arc (inside corner of 45 degrees for G41). Line +X on y = 0, offset
// to y = 5. Arc from (20,0) to (20,20) about (10,10): R = 10*sqrt(2), offset R' = R - 5. Corner:
// y = 5 meets the offset circle at x = 10 + sqrt(R'^2 - 25) (the root nearer the corner).
// G40 Type A: perpendicular to the arc's end, (20,20) - 5*(1,1)/sqrt(2).
CAM_TEST(CutterComp, LineToArcInsideCornerIntersection) {
  const char* prog =
      "G90 G17 G21 G0 X0 Y-10 Z0\n"    // 1
      "G41 D1 G1 X0 Y0 F300\n"         // 2
      "X20\n"                          // 3
      "G3 X20 Y20 I-10 J10\n"          // 4
      "G40 G1 X30 Y20\n"               // 5
      "M30\n";
  const double rp = 10 * kS2 - 5;
  const double h = 5 / kS2;
  auto r = interpret(prog, compOptions(CompStartup::kTypeA));
  CAM_ASSERT(r.ok());
  expectPath(compensated(r.value()),
             {{2, MotionKind::kLinear, {0, 5, 0}},
              {3, MotionKind::kLinear, {10 + std::sqrt(rp * rp - 25), 5, 0}},
              {4, MotionKind::kArc, {20 - h, 20 - h, 0}, {10, 10, 0}, true},
              {5, MotionKind::kLinear, {30, 20, 0}}},
             {0, -10, 0}, 1e-9);
}

// O00104: pocket wall 60 x 40 with R8 corners, G42 inside, r = 5: lines offset 5 inwards, corner
// arcs R8 - 5 = R3 about the programmed centres.
CAM_TEST(CutterComp, PocketWithArcCornersInside) {
  const std::string prog = ::cam::testing::readDataFile("fixtures/gcode/haas_corpus/O00104_pocket_arc_corners.nc");
  CAM_ASSERT(!prog.empty());
  auto r = interpret(prog, compOptions(CompStartup::kTypeA));
  CAM_ASSERT(r.ok());
  expectPath(compensated(r.value()),
             {{11, MotionKind::kLinear, {5, 8, -3}},
              {12, MotionKind::kLinear, {5, 32, -3}},
              {13, MotionKind::kArc, {8, 35, -3}, {8, 32, 0}, false},
              {14, MotionKind::kLinear, {52, 35, -3}},
              {15, MotionKind::kArc, {55, 32, -3}, {52, 32, 0}, false},
              {16, MotionKind::kLinear, {55, 8, -3}},
              {17, MotionKind::kArc, {52, 5, -3}, {52, 8, 0}, false},
              {18, MotionKind::kLinear, {8, 5, -3}},
              {19, MotionKind::kArc, {5, 8, -3}, {8, 8, 0}, false},
              {20, MotionKind::kLinear, {30, 20, -3}}},
             {30, 20, -3});
  // A 20 mm tool (r = 10) cannot follow the R8 inside corners: the control alarms.
  auto big = interpret(prog, compOptions(CompStartup::kTypeA, 20.0));
  CAM_ASSERT(!big.ok());
  CAM_EXPECT(contains(big.error().message, "line 13:"));
  CAM_EXPECT(contains(big.error().message, "not larger than the cutter compensation radius"));
}

// 10 x 10 square, inside (CW, G42). r = 6: the offset of the top edge (y = 4) and of the right
// edge (x = 4) meet at (4,4), left of where the top edge's tool move starts (6,4), so the tool
// would run backwards along line 4: interference alarm on line 4. r = 4 fits: (4,4)-(6,6) square.
CAM_TEST(CutterComp, InsideCornerTooSmallForTool) {
  const char* prog =
      "G90 G17 G21 G0 X5 Y5 Z-1\n"     // 1
      "G42 D1 G1 X0 Y0 F100\n"         // 2
      "Y10\n"                          // 3
      "X10\n"                          // 4
      "Y0\n"                           // 5
      "X0\n"                           // 6
      "G40 X5 Y5\n"                    // 7
      "M30\n";
  auto bad = interpret(prog, compOptions(CompStartup::kTypeA, 12.0));
  CAM_ASSERT(!bad.ok());
  CAM_EXPECT(contains(bad.error().message, "line 4:"));
  CAM_EXPECT(contains(bad.error().message, "interference"));
  auto ok = interpret(prog, compOptions(CompStartup::kTypeA, 8.0));
  CAM_ASSERT(ok.ok());
  expectPath(compensated(ok.value()),
             {{2, MotionKind::kLinear, {4, 0, -1}},
              {3, MotionKind::kLinear, {4, 6, -1}},
              {4, MotionKind::kLinear, {6, 6, -1}},
              {5, MotionKind::kLinear, {6, 4, -1}},
              {6, MotionKind::kLinear, {0, 4, -1}},
              {7, MotionKind::kLinear, {5, 5, -1}}},
             {5, 5, -1});
}

// One Z-only block inside comp is held and run at the corner point once the next XY move is
// known; two in a row exceed the look-ahead we model and are refused.
CAM_TEST(CutterComp, ZOnlyBlockRunsAtCornerPoint) {
  const char* prog =
      "G90 G17 G21 G0 X-10 Y-10 Z-2\n" // 1
      "G41 D1 G1 X0 Y0 F300\n"         // 2
      "Y40\n"                          // 3
      "Z-3\n"                          // 4
      "X40\n"                          // 5
      "G40 X50 Y50\n"                  // 6
      "M30\n";
  auto r = interpret(prog, compOptions(CompStartup::kTypeA));
  CAM_ASSERT(r.ok());
  const auto got = compensated(r.value());
  CAM_ASSERT(got.size() == 5);
  CAM_EXPECT(got[1].line == 3 && nearlyEqual(got[1].to, Vec3{-5, 45, -2}, 1e-9));
  CAM_EXPECT(got[2].line == 4 && nearlyEqual(got[2].to, Vec3{-5, 45, -3}, 1e-9));
  CAM_EXPECT(got[3].line == 5 && nearlyEqual(got[3].to, Vec3{40, 45, -3}, 1e-9));
  auto two = interpret(
      "G90 G17 G21 G0 X-10 Y-10 Z-2\nG41 D1 G1 X0 Y0 F300\nY40\nZ-3\nZ-4\nX40\nG40 X50 Y50\nM30\n",
      compOptions(CompStartup::kTypeA));
  CAM_ASSERT(!two.ok());
  CAM_EXPECT(contains(two.error().message, "line 5:"));
}

CAM_TEST(CutterComp, ControlAlarmsAndCannotVerify) {
  const auto opt = compOptions(CompStartup::kTypeA);
  auto expectErr = [&](const char* prog, const char* part, const InterpOptions& o) {
    auto r = interpret(prog, o);
    CAM_EXPECT(!r.ok());
    if (!r.ok()) {
      if (!contains(r.error().message, part)) ::cam::testing::reportFailure(__FILE__, __LINE__, r.error().message);
    }
  };
  // Start-up and cancel on arcs.
  expectErr("G0 X0 Y0 Z0\nG41 D1 G2 X10 Y0 R5 F100\nM30\n", "line 2: G41/G42 must be on a G0/G1", opt);
  expectErr("G0 X0 Y-5 Z0\nG41 D1 G1 X0 Y0 F100\nX10\nG40 G2 X20 Y0 R5\nM30\n", "line 4: G40 must be", opt);
  // G40 without an XY move.
  expectErr("G0 X0 Y-5 Z0\nG41 D1 G1 X0 Y0 F100\nX10\nG40\nM30\n", "line 4: G40 must be", opt);
  // D register missing from the table, or never given.
  expectErr("G0 X0 Y-5 Z0\nG41 D7 G1 X0 Y0 F100\n", "no value for D7", opt);
  expectErr("G0 X0 Y-5 Z0\nG41 G1 X0 Y0 F100\n", "without a D register", opt);
  // Machine profile not filled in.
  InterpOptions noProfile;
  noProfile.dOffsets = {{1, 10.0}};
  expectErr("G0 X0 Y-5 Z0\nG41 D1 G1 X0 Y0 F100\n", "Setting 40", noProfile);
  InterpOptions noStartup = noProfile;
  noStartup.dOffsetMeasure = DOffsetMeasure::kRadius;
  expectErr("G0 X0 Y-5 Z0\nG41 D1 G1 X0 Y0 F100\n", "Setting 58", noStartup);
  // G18/G19 compensation.
  expectErr("G0 X0 Y-5 Z0\nG18 G41 D1 G1 X0 Y0 F100\n", "G18/G19", opt);
  // Program end, tool change, cycle, G28, plane change, D change while comp is active.
  const std::string on = "G0 X0 Y-5 Z0\nG41 D1 G1 X0 Y0 F100\nX10\n";
  expectErr((on + "M30\n").c_str(), "line 4: program end with cutter compensation active", opt);
  expectErr((on + "T2 M6\n").c_str(), "line 4: tool change", opt);
  expectErr((on + "G81 X5 Y5 Z-5 R1 F100\n").c_str(), "line 4: canned cycle", opt);
  expectErr((on + "G28 G91 Z0\n").c_str(), "line 4: G28", opt);
  expectErr((on + "G19\n").c_str(), "line 4: plane change", opt);
  expectErr((on + "D2 X20\n").c_str(), "line 4: D changed", opt);
  expectErr((on + "G42 X20\n").c_str(), "line 4: G41/G42 while", opt);
  // End of file with comp still on.
  expectErr(on.c_str(), "G40 missing", opt);
  // Direction reversal.
  expectErr("G0 X0 Y-5 Z0\nG41 D1 G1 X0 Y0 F100\nX10\nX0\nG40 X0 Y-5\nM30\n", "reverses direction", opt);
  // Radius D values: D1 = 5 radius gives the same path as 10 diameter.
  InterpOptions radius = opt;
  radius.dOffsetMeasure = DOffsetMeasure::kRadius;
  radius.dOffsets = {{1, 5.0}};
  auto rr = interpret("G0 X0 Y-5 Z0\nG41 D1 G1 X0 Y0 F100\nX10\nG40 X10 Y-5\nM30\n", radius);
  CAM_ASSERT(rr.ok());
  CAM_EXPECT(nearlyEqual(compensated(rr.value())[0].to, Vec3{0, 5, 0}, 1e-12));
}

// ---------------------------------------------------------------- subprograms

CAM_TEST(Subprograms, LocalSubroutineRepeatedThreeTimes) {
  auto r = interpret(
      "G90 G0 X0 Y0 Z5\n"              // 1
      "M97 P100 L3\n"                  // 2
      "G0 Z10\n"                       // 3
      "M30\n"                          // 4
      "N100 G91 G1 X10. F100\n"        // 5
      "G90 M99\n");                    // 6
  CAM_ASSERT(r.ok());
  const auto& m = r.value().motions;
  CAM_ASSERT(m.size() == 5);
  for (int i = 1; i <= 3; ++i) {
    CAM_EXPECT(m[i].line == 5 && m[i].kind == MotionKind::kLinear);
    CAM_EXPECT(nearlyEqual(m[i].to, Vec3{10.0 * i, 0, 5}, 1e-12));
  }
  CAM_EXPECT(m[4].line == 3 && nearlyEqual(m[4].to, Vec3{30, 0, 10}, 1e-12));
  CAM_EXPECT(r.value().reachedEnd);
}

CAM_TEST(Subprograms, ExternalNestedTwoDeep) {
  InterpOptions opt;
  opt.mainProgramName = "O1";
  opt.subprograms[1000] = "%\nO1000\nG1 X5 F100\nM98 P2000 L2\nG1 Y5\nM99\n%\n";
  opt.subprograms[2000] = "O2000 (INNER)\nG91 G1 Z-1.\nG90 M99\n";
  auto r = interpret("O1\nG90 G0 X0 Y0 Z5\nM98 P1000\nM30\n", opt);
  CAM_ASSERT(r.ok());
  const auto& m = r.value().motions;
  CAM_ASSERT(m.size() == 5);
  CAM_EXPECT(m[0].program == "O1" && m[0].line == 2);
  CAM_EXPECT(m[1].program == "O1000" && m[1].line == 3 && nearlyEqual(m[1].to, Vec3{5, 0, 5}, 1e-12));
  CAM_EXPECT(m[2].program == "O2000" && m[2].line == 2 && nearlyEqual(m[2].to, Vec3{5, 0, 4}, 1e-12));
  CAM_EXPECT(m[3].program == "O2000" && m[3].line == 2 && nearlyEqual(m[3].to, Vec3{5, 0, 3}, 1e-12));
  CAM_EXPECT(m[4].program == "O1000" && m[4].line == 5 && nearlyEqual(m[4].to, Vec3{5, 5, 3}, 1e-12));
  CAM_EXPECT(r.value().programNumber == "1");  // subprogram O headers do not replace it

  // An error inside the inner program names it and the call chain.
  opt.subprograms[2000] = "O2000\nG91 G1 Z-1.\nG187\nM99\n";
  auto bad = interpret("O1\nG90 G0 X0 Y0 Z5\nM98 P1000\nM30\n", opt);
  CAM_ASSERT(!bad.ok());
  CAM_EXPECT(contains(bad.error().message, "O2000 line 3: unsupported G code"));
  CAM_EXPECT(contains(bad.error().message, "[called from O1000 line 4] [called from O1 line 3]"));
}

CAM_TEST(Subprograms, MissingProgramAndLabel) {
  auto r = interpret("G0 X0 Y0 Z5\nM98 P9999\nM30\n");
  CAM_ASSERT(!r.ok());
  CAM_EXPECT(contains(r.error().message, "line 2: M98: program O9999 was not supplied"));
  auto l = interpret("G0 X0 Y0 Z5\nM97 P55\nM30\nN56 M99\n");
  CAM_ASSERT(!l.ok());
  CAM_EXPECT(contains(l.error().message, "line 2: M97: no block N55"));
  auto dup = interpret("G0 X0 Y0 Z5\nM97 P55\nM30\nN55 M99\nN55 M99\n");
  CAM_ASSERT(!dup.ok());
  CAM_EXPECT(contains(dup.error().message, "more than once"));
}

CAM_TEST(Subprograms, ReturnWithoutCallerAndOtherFlowErrors) {
  auto r = interpret("G0 X0 Y0 Z5\nM99\n");
  CAM_ASSERT(!r.ok());
  CAM_EXPECT(contains(r.error().message, "line 2: M99 in the main program"));
  // Subprogram text runs out without M99.
  InterpOptions opt;
  opt.subprograms[10] = "O10\nG0 X1\n";
  auto noRet = interpret("G0 X0 Y0 Z5\nM98 P10\nM30\n", opt);
  CAM_ASSERT(!noRet.ok());
  CAM_EXPECT(contains(noRet.error().message, "O10 line 2: subprogram ends without M99"));
  // Header names a different program.
  opt.subprograms[10] = "O11\nM99\n";
  auto hdr = interpret("M98 P10\nM30\n", opt);
  CAM_EXPECT(!hdr.ok() && contains(hdr.error().message, "does not match"));
  // Self-recursion hits the nesting limit (4 levels by default).
  opt.subprograms[10] = "O10\nM98 P10\nM99\n";
  auto deep = interpret("M98 P10\nM30\n", opt);
  CAM_ASSERT(!deep.ok());
  CAM_EXPECT(contains(deep.error().message, "nesting deeper than 4 levels"));
  // Four levels are allowed.
  InterpOptions four;
  four.subprograms[1] = "M98 P2\nM99\n";
  four.subprograms[2] = "M98 P3\nM99\n";
  four.subprograms[3] = "M98 P4\nM99\n";
  four.subprograms[4] = "G0 X1 Y1 Z1\nM99\n";
  CAM_EXPECT(interpret("M98 P1\nM30\n", four).ok());
  // M99 P, L without a call, L0, P shared with a dwell.
  CAM_EXPECT(!interpret("M97 P5\nM30\nN5 M99 P3\n").ok());
  CAM_EXPECT(!interpret("G0 X1 L2\n").ok());
  CAM_EXPECT(!interpret("M97 P5 L0\nM30\nN5 M99\n").ok());
  CAM_EXPECT(!interpret("G4 P1 M97 P5\nM30\nN5 M99\n").ok());
  // Runaway repeat counts stop at the block limit.
  InterpOptions limit;
  limit.maxBlocks = 1000;
  auto run = interpret("M97 P5 L99999\nM30\nN5 G0 X1\nM99\n", limit);
  CAM_EXPECT(!run.ok() && contains(run.error().message, "blocks executed"));
}

// ---------------------------------------------------------------- corpus

CAM_TEST(HaasCorpus, LocalSubroutineDrilling) {
  const std::string prog = ::cam::testing::readDataFile("fixtures/gcode/haas_corpus/O00102_local_sub_drill.nc");
  CAM_ASSERT(!prog.empty());
  auto r = interpret(prog);
  CAM_ASSERT(r.ok());
  CAM_EXPECT(r.value().reachedEnd);
  // Holes at the bottom of each cycle: 4 for the spot drill (Z-1), 4 for the drill (Z-12).
  std::vector<Vec2> spot, drill;
  for (const auto& m : r.value().motions) {
    if (!m.fromCycle || m.kind != MotionKind::kLinear) continue;
    if (m.tool == 2 && std::fabs(m.to.z + 1) < 1e-9) spot.push_back(xy(m.to));
    if (m.tool == 3 && std::fabs(m.to.z + 12) < 1e-9) drill.push_back(xy(m.to));
  }
  const std::vector<Vec2> holes{{10, 10}, {30, 10}, {30, 30}, {10, 30}};
  CAM_ASSERT(spot.size() == 4 && drill.size() == 4);
  for (int i = 0; i < 4; ++i) {
    CAM_EXPECT(nearlyEqual(spot[i], holes[i], 1e-12));
    CAM_EXPECT(nearlyEqual(drill[i], holes[i], 1e-12));
  }
}

CAM_TEST(HaasCorpus, ProfileInSubprogramAtTwoDepths) {
  const std::string main = ::cam::testing::readDataFile("fixtures/gcode/haas_corpus/O00103_main_m98.nc");
  const std::string sub = ::cam::testing::readDataFile("fixtures/gcode/haas_corpus/O01000.nc");
  CAM_ASSERT(!main.empty() && !sub.empty());
  InterpOptions opt = compOptions(CompStartup::kTypeA);
  opt.subprograms[1000] = sub;
  auto r = interpret(main, opt);
  CAM_ASSERT(r.ok());
  const auto got = compensated(r.value());
  CAM_ASSERT(got.size() == 12);
  for (int pass = 0; pass < 2; ++pass) {
    const double z = pass == 0 ? -2 : -4;
    const Motion* m = &got[pass * 6];
    CAM_EXPECT(m[0].program == "O1000" && m[0].line == 4 && nearlyEqual(m[0].to, Vec3{-5, 0, z}, 1e-9));
    CAM_EXPECT(m[2].line == 6 && nearlyEqual(m[2].to, Vec3{45, 45, z}, 1e-9));
    CAM_EXPECT(m[5].line == 9 && nearlyEqual(m[5].to, Vec3{-10, -10, z}, 1e-9));
  }
  // Without the subprogram the job cannot be verified.
  auto missing = interpret(main, compOptions(CompStartup::kTypeA));
  CAM_EXPECT(!missing.ok() && contains(missing.error().message, "line 11: M98: program O1000"));
}
