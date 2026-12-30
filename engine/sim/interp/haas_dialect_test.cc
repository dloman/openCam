// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
//
// V6 tests: subprograms (M97/M98/M99) and cutter compensation (G41/G42/G40). Every expected tool
// centre below was computed by hand from the programmed contour and the comp radius; the working
// is in the comments. Tolerance 1e-9 mm unless stated.
#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

#include "engine/sim/interp/gcode_interpreter.h"
#include "engine/sim/interp/test_dialect.h"
#include "engine/testing/cam_test.h"
#include "engine/testing/data_file.h"

using namespace cam;
using namespace cam::sim;
using namespace cam::sim::testdialect;

namespace {

const double kS2 = std::sqrt(2.0);

bool contains(const std::string& s, const std::string& part) { return s.find(part) != std::string::npos; }

InterpOptions compOptions(CompStartup startup, double d1Diameter = 10.0) {
  InterpOptions opt = haasTestOptions();
  changeSettings(opt, {{"d_offset_measure", setting("diameter")}});
  changeSettings(opt, {{"comp_startup", setting(startup == CompStartup::kTypeA ? "type_a" : "type_b")},
                       {"comp_style", setting("fanuc")}});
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
      "G90 G17 G21 G0 X10. Y-10. Z-2.\n"   // 1
      "G41 D1 G1 X0. Y0. F300\n"         // 2
      "Y40.\n"                          // 3
      "X40.\n"                          // 4
      "G40 X50. Y30.\n"                  // 5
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
      "G90 G17 G21 G0 X0. Y-10. Z-2.\n"   // 1
      "G42 D1 G1 X0. Y0. F300\n"         // 2
      "X40.\n"                          // 3
      "X0. Y40.\n"                       // 4
      "G40 X-10. Y40.\n"                 // 5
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
      "G90 G17 G21 G0 X-10. Y-5. Z-2.\n"  // 1
      "G41 D1 G1 X0. Y5. F300\n"         // 2
      "Y35.\n"                          // 3
      "G2 X5. Y40. I5. J0.\n"              // 4
      "G1 X55.\n"                       // 5
      "G2 X60. Y35. I0. J-5.\n"            // 6
      "G1 Y5.\n"                        // 7
      "G2 X55. Y0. I-5. J0.\n"             // 8
      "G1 X5.\n"                        // 9
      "G2 X0. Y5. I0. J5.\n"               // 10
      "G40 G1 X-10. Y-5.\n"              // 11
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
      "G90 G17 G21 G0 X0. Y-10. Z0.\n"    // 1
      "G41 D1 G1 X0. Y0. F300\n"         // 2
      "X20.\n"                          // 3
      "G3 X20. Y20. I-10. J10.\n"          // 4
      "G40 G1 X30. Y20.\n"               // 5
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
      "G90 G17 G21 G0 X5. Y5. Z-1.\n"     // 1
      "G42 D1 G1 X0. Y0. F100\n"         // 2
      "Y10.\n"                          // 3
      "X10.\n"                          // 4
      "Y0.\n"                           // 5
      "X0.\n"                           // 6
      "G40 X5. Y5.\n"                    // 7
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
      "G90 G17 G21 G0 X-10. Y-10. Z-2.\n" // 1
      "G41 D1 G1 X0. Y0. F300\n"         // 2
      "Y40.\n"                          // 3
      "Z-3.\n"                          // 4
      "X40.\n"                          // 5
      "G40 X50. Y50.\n"                  // 6
      "M30\n";
  auto r = interpret(prog, compOptions(CompStartup::kTypeA));
  CAM_ASSERT(r.ok());
  const auto got = compensated(r.value());
  CAM_ASSERT(got.size() == 5);
  CAM_EXPECT(got[1].line == 3 && nearlyEqual(got[1].to, Vec3{-5, 45, -2}, 1e-9));
  CAM_EXPECT(got[2].line == 4 && nearlyEqual(got[2].to, Vec3{-5, 45, -3}, 1e-9));
  CAM_EXPECT(got[3].line == 5 && nearlyEqual(got[3].to, Vec3{40, 45, -3}, 1e-9));
  auto two = interpret(
      "G90 G17 G21 G0 X-10. Y-10. Z-2.\nG41 D1 G1 X0. Y0. F300\nY40.\nZ-3.\nZ-4.\nX40.\nG40 X50. Y50.\nM30\n",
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
  expectErr("G0 X0. Y0. Z0.\nG41 D1 G2 X10. Y0. R5. F100\nM30\n", "line 2: G41/G42 must be on a G0/G1", opt);
  expectErr("G0 X0. Y-5. Z0.\nG41 D1 G1 X0. Y0. F100\nX10.\nG40 G2 X20. Y0. R5.\nM30\n", "line 4: G40 must be", opt);
  // G40 without an XY move.
  expectErr("G0 X0. Y-5. Z0.\nG41 D1 G1 X0. Y0. F100\nX10.\nG40\nM30\n", "line 4: G40 must be", opt);
  // D register missing from the table, or never given.
  expectErr("G0 X0. Y-5. Z0.\nG41 D7 G1 X0. Y0. F100\n", "no value for D7", opt);
  expectErr("G0 X0. Y-5. Z0.\nG41 G1 X0. Y0. F100\n", "without a D register", opt);
  // Machine profile not filled in.
  InterpOptions noProfile = haasTestOptions();
  noProfile.dOffsets = {{1, 10.0}};
  expectErr("G0 X0. Y-5. Z0.\nG41 D1 G1 X0. Y0. F100\n", "Setting 40", noProfile);
  InterpOptions noStartup = noProfile;
  changeSettings(noStartup, {{"d_offset_measure", setting("radius")}});
  expectErr("G0 X0. Y-5. Z0.\nG41 D1 G1 X0. Y0. F100\n", "Setting 58", noStartup);
  // G18/G19 compensation.
  expectErr("G0 X0. Y-5. Z0.\nG18 G41 D1 G1 X0. Y0. F100\n", "G18/G19", opt);
  // Program end, tool change, cycle, G28, plane change, D change while comp is active.
  const std::string on = "G0 X0. Y-5. Z0.\nG41 D1 G1 X0. Y0. F100\nX10.\n";
  expectErr((on + "M30\n").c_str(), "line 4: program end with cutter compensation active", opt);
  expectErr((on + "T2 M6\n").c_str(), "line 4: tool change", opt);
  expectErr((on + "G81 X5. Y5. Z-5. R1. F100\n").c_str(), "line 4: canned cycle", opt);
  expectErr((on + "G28 G91 Z0.\n").c_str(), "line 4: G28", opt);
  expectErr((on + "G19\n").c_str(), "line 4: plane change", opt);
  expectErr((on + "D2 X20.\n").c_str(), "line 4: D changed", opt);
  expectErr((on + "G42 X20.\n").c_str(), "line 4: G41/G42 while", opt);
  // End of file with comp still on.
  expectErr(on.c_str(), "G40 missing", opt);
  // Direction reversal.
  expectErr("G0 X0. Y-5. Z0.\nG41 D1 G1 X0. Y0. F100\nX10.\nX0.\nG40 X0. Y-5.\nM30\n", "reverses direction", opt);
  // Radius D values: D1 = 5 radius gives the same path as 10 diameter.
  InterpOptions radius = opt;
  changeSettings(radius, {{"d_offset_measure", setting("radius")}});
  radius.dOffsets = {{1, 5.0}};
  auto rr = interpret("G0 X0. Y-5. Z0.\nG41 D1 G1 X0. Y0. F100\nX10.\nG40 X10. Y-5.\nM30\n", radius);
  CAM_ASSERT(rr.ok());
  CAM_EXPECT(nearlyEqual(compensated(rr.value())[0].to, Vec3{0, 5, 0}, 1e-12));
}

// ---------------------------------------------------------------- subprograms

CAM_TEST(Subprograms, LocalSubroutineRepeatedThreeTimes) {
  auto r = interpret(
      "G90 G0 X0. Y0. Z5.\n"              // 1
      "M97 P100 L3\n"                  // 2
      "G0 Z10.\n"                       // 3
      "M30\n"                          // 4
      "N100 G91 G1 X10. F100\n"        // 5
      "G90 M99\n", haasTestOptions());                    // 6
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
  InterpOptions opt = haasTestOptions();
  opt.mainProgramName = "O1";
  opt.subprograms[1000] = "%\nO1000\nG1 X5. F100\nM98 P2000 L2\nG1 Y5.\nM99\n%\n";
  opt.subprograms[2000] = "O2000 (INNER)\nG91 G1 Z-1.\nG90 M99\n";
  auto r = interpret("O1\nG90 G0 X0. Y0. Z5.\nM98 P1000\nM30\n", opt);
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
  opt.subprograms[2000] = "O2000\nG91 G1 Z-1.\nG150\nM99\n";
  auto bad = interpret("O1\nG90 G0 X0. Y0. Z5.\nM98 P1000\nM30\n", opt);
  CAM_ASSERT(!bad.ok());
  CAM_EXPECT(contains(bad.error().message, "O2000 line 3: unsupported G code"));
  CAM_EXPECT(contains(bad.error().message, "[called from O1000 line 4] [called from O1 line 3]"));
}

CAM_TEST(Subprograms, MissingProgramAndLabel) {
  auto r = interpret("G0 X0. Y0. Z5.\nM98 P9999\nM30\n", haasTestOptions());
  CAM_ASSERT(!r.ok());
  CAM_EXPECT(contains(r.error().message, "line 2: M98: program O9999 was not supplied"));
  auto l = interpret("G0 X0. Y0. Z5.\nM97 P55\nM30\nN56 M99\n", haasTestOptions());
  CAM_ASSERT(!l.ok());
  CAM_EXPECT(contains(l.error().message, "line 2: M97: no block N55"));
  auto dup = interpret("G0 X0. Y0. Z5.\nM97 P55\nM30\nN55 M99\nN55 M99\n", haasTestOptions());
  CAM_ASSERT(!dup.ok());
  CAM_EXPECT(contains(dup.error().message, "more than once"));
}

CAM_TEST(Subprograms, ReturnWithoutCallerAndOtherFlowErrors) {
  auto r = interpret("G0 X0. Y0. Z5.\nM99\n", haasTestOptions());
  CAM_ASSERT(!r.ok());
  CAM_EXPECT(contains(r.error().message, "line 2: M99 in the main program"));
  // Subprogram text runs out without M99.
  InterpOptions opt = haasTestOptions();
  opt.subprograms[10] = "O10\nG0 X1.\n";
  auto noRet = interpret("G0 X0. Y0. Z5.\nM98 P10\nM30\n", opt);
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
  InterpOptions four = haasTestOptions();
  four.subprograms[1] = "M98 P2\nM99\n";
  four.subprograms[2] = "M98 P3\nM99\n";
  four.subprograms[3] = "M98 P4\nM99\n";
  four.subprograms[4] = "G0 X1. Y1. Z1.\nM99\n";
  CAM_EXPECT(interpret("M98 P1\nM30\n", four).ok());
  // M99 P, L without a call, L0, P shared with a dwell.
  CAM_EXPECT(!interpret("M97 P5\nM30\nN5 M99 P3\n", haasTestOptions()).ok());
  CAM_EXPECT(!interpret("G0 X1. L2\n", haasTestOptions()).ok());
  CAM_EXPECT(!interpret("M97 P5 L0\nM30\nN5 M99\n", haasTestOptions()).ok());
  CAM_EXPECT(!interpret("G4 P1 M97 P5\nM30\nN5 M99\n", haasTestOptions()).ok());
  // Runaway repeat counts stop at the block limit.
  InterpOptions limit = haasTestOptions();
  limit.maxBlocks = 1000;
  auto run = interpret("M97 P5 L99999\nM30\nN5 G0 X1.\nM99\n", limit);
  CAM_EXPECT(!run.ok() && contains(run.error().message, "blocks executed"));
}

// ---------------------------------------------------------------- corpus

CAM_TEST(HaasCorpus, LocalSubroutineDrilling) {
  const std::string prog = ::cam::testing::readDataFile("fixtures/gcode/haas_corpus/O00102_local_sub_drill.nc");
  CAM_ASSERT(!prog.empty());
  auto r = interpret(prog, haasTestOptions());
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

// ================================================================ V6 Haas dialect: codes, cycles,
// offsets. Expected motions are computed by hand in the comments; tolerance 1e-9 mm unless stated.
// [WB p.N] = Haas Mill Programming Workbook (January 2005), the source for the behaviour tested.

namespace {

bool isNaN(double v) { return std::isnan(v); }

// Component-wise comparison where NaN (position unknown) equals NaN.
bool sameVec(Vec3 a, Vec3 b, double tol) {
  auto same = [tol](double x, double y) { return (isNaN(x) && isNaN(y)) || std::fabs(x - y) <= tol; };
  return same(a.x, b.x) && same(a.y, b.y) && same(a.z, b.z);
}

// Runs and expects a refusal of `kind` whose message contains `part` (and "line N:" when given).
void expectRefused(const std::string& prog, const InterpOptions& opt, RefusalKind kind, const std::string& part,
                   int line = 0, int srcLine = __builtin_LINE()) {
  InterpFailure f;
  auto r = interpret(prog, opt, &f);
  if (r.ok()) {
    ::cam::testing::reportFailure(__FILE__, srcLine, "expected a refusal containing '" + part + "'");
    return;
  }
  if (f.kind != kind)
    ::cam::testing::reportFailure(__FILE__, srcLine, std::string("refusal kind ") + refusalKindName(f.kind) +
                                                         ", wanted " + refusalKindName(kind) + ": " + f.message);
  if (f.message != r.error().message) ::cam::testing::reportFailure(__FILE__, srcLine, "failure message differs");
  if (!contains(r.error().message, part))
    ::cam::testing::reportFailure(__FILE__, srcLine, "message '" + r.error().message + "' lacks '" + part + "'");
  if (line > 0 && !contains(r.error().message, "line " + std::to_string(line) + ":"))
    ::cam::testing::reportFailure(__FILE__, srcLine, "message '" + r.error().message + "' not on line " + std::to_string(line));
}

struct Mv {
  MotionKind kind;
  Vec3 to;
  double feed = -1;  // < 0: not checked
};

// Checks kinds, end points and continuity of motions[first..] against `want`.
void expectMotions(const std::vector<Motion>& got, std::size_t first, const std::vector<Mv>& want,
                   int srcLine = __builtin_LINE()) {
  if (got.size() != first + want.size()) {
    ::cam::testing::reportFailure(__FILE__, srcLine, "motion count " + std::to_string(got.size() - first) + ", wanted " +
                                                         std::to_string(want.size()));
    return;
  }
  for (std::size_t i = 0; i < want.size(); ++i) {
    const Motion& m = got[first + i];
    if (m.kind != want[i].kind || !sameVec(m.to, want[i].to, 1e-9) ||
        (want[i].feed >= 0 && std::fabs(m.feed - want[i].feed) > 1e-9))
      ::cam::testing::reportFailure(__FILE__, srcLine, "motion " + std::to_string(i) + " differs: to (" +
                                                           std::to_string(m.to.x) + ", " + std::to_string(m.to.y) + ", " +
                                                           std::to_string(m.to.z) + ")");
    if (i + first > 0 && !sameVec(m.from, got[first + i - 1].to, 1e-9))
      ::cam::testing::reportFailure(__FILE__, srcLine, "motion " + std::to_string(i) + " does not start where the last ended");
  }
}

std::vector<Vec3> cycleBottoms(const InterpResult& r, double z) {
  std::vector<Vec3> out;
  for (const auto& m : r.motions)
    if (m.fromCycle && m.kind == MotionKind::kLinear && std::fabs(m.to.z - z) < 1e-9) out.push_back(m.to);
  return out;
}

}  // namespace

// ---------------------------------------------------------------- M codes

// M codes run after the block's motion [WB p.19-20]: the rapid on line 1 runs with the spindle
// still stopped; M04 / M05 / M03 change the direction recorded on later motions.
CAM_TEST(HaasMCodes, SpindleStateAfterTheBlocksMotion) {
  auto r = interpret("G90 G0 X0. Y0. Z10. S1000 M03\nG1 Z0. F100\nM04\nG1 Z-1.\nM05\nG0 Z10.\nM30\n", haasTestOptions());
  CAM_ASSERT(r.ok());
  const auto& m = r.value().motions;
  CAM_ASSERT(m.size() == 4);
  CAM_EXPECT(!m[0].spindleOn && m[0].spindleDirection == 0);
  CAM_EXPECT(m[1].spindleOn && m[1].spindleDirection == 1);
  CAM_EXPECT(m[2].spindleOn && m[2].spindleDirection == -1);
  CAM_EXPECT(!m[3].spindleOn && m[3].spindleDirection == 0);
  CAM_EXPECT(m[1].spindleRpm == 1000.0);
}

// M06 loads the selected tool and stops spindle and coolant [WB p.19]; the tool change is an event.
CAM_TEST(HaasMCodes, ToolChangeStopsSpindleAndCoolant) {
  auto r = interpret("T3 M06\nG90 G0 X0. Y0. Z10. S900 M03\nM08\nT4\nG0 Z20.\nM06\nG0 Z30.\nM30\n", haasTestOptions());
  CAM_ASSERT(r.ok());
  const auto& m = r.value().motions;
  CAM_ASSERT(m.size() == 3);
  CAM_EXPECT(m[0].tool == 3 && m[0].requestedTool == 3 && !m[0].floodCoolant);
  CAM_EXPECT(m[1].tool == 3 && m[1].requestedTool == 4 && m[1].floodCoolant && m[1].spindleOn);
  CAM_EXPECT(m[2].tool == 4 && !m[2].floodCoolant && !m[2].spindleOn);
  int changes = 0;
  for (const auto& e : r.value().events)
    if (e.kind == EventKind::kToolChange) {
      ++changes;
      CAM_EXPECT((changes == 1 && e.tool == 3 && e.line == 1 && e.motionIndex == 0) ||
                 (changes == 2 && e.tool == 4 && e.line == 6 && e.motionIndex == 2));
    }
  CAM_EXPECT(changes == 2);
  // M06 with motion in the block: the order is not modelled.
  expectRefused("T1 M06 G0 X1.\n", haasTestOptions(), RefusalKind::kCannotVerify, "M06 in a block with motion", 1);
}

CAM_TEST(HaasMCodes, OneMCodePerBlock) {
  expectRefused("G0 X0. Y0. Z1.\nM03 M08\n", haasTestOptions(), RefusalKind::kControlAlarm, "more than one M code", 2);
}

// M00 stops spindle and coolant [WB p.19]. M01 does the same with OPT STOP on, nothing with it
// off, and (switch unknown) is taken as stopping, the worst case for the checks that follow.
CAM_TEST(HaasMCodes, ProgramStopAndOptionalStop) {
  const std::string prog = "G90 G0 X0. Y0. Z10. S500 M03\nM08\nM01\nG0 Z20.\nM00\nG0 Z30.\nM30\n";
  InterpOptions off = haasTestOptions();
  changeSettings(off, {{"optional_stop", setting("off")}});
  auto a = interpret(prog, off);
  CAM_ASSERT(a.ok());
  CAM_EXPECT(a.value().motions[1].spindleOn && a.value().motions[1].floodCoolant);
  CAM_EXPECT(!a.value().motions[2].spindleOn && !a.value().motions[2].floodCoolant);
  auto b = interpret(prog, haasTestOptions());
  CAM_ASSERT(b.ok());
  CAM_EXPECT(!b.value().motions[1].spindleOn);
  bool sawOptional = false, sawStop = false;
  for (const auto& e : b.value().events) {
    if (e.kind == EventKind::kOptionalStop) {
      sawOptional = true;
      CAM_EXPECT(!e.switchKnown && e.stops && e.line == 3);
    }
    if (e.kind == EventKind::kProgramStop) sawStop = e.line == 5;
  }
  CAM_EXPECT(sawOptional && sawStop);
}

CAM_TEST(HaasMCodes, CoolantOrientAndRefusedCodes) {
  auto r = interpret("G90 G0 X0. Y0. Z10. S500 M03\nM88\nG0 Z11.\nM08\nG0 Z12.\nM89\nG0 Z13.\nM09\nG0 Z14.\nM19\nG0 Z15.\nM30\n", haasTestOptions());
  CAM_ASSERT(r.ok());
  const auto& m = r.value().motions;
  CAM_ASSERT(m.size() == 6);
  CAM_EXPECT(m[1].throughSpindleCoolant && !m[1].floodCoolant);
  CAM_EXPECT(m[2].throughSpindleCoolant && m[2].floodCoolant);
  CAM_EXPECT(!m[3].throughSpindleCoolant && m[3].floodCoolant);
  CAM_EXPECT(!m[4].throughSpindleCoolant && !m[4].floodCoolant && m[4].spindleOn);
  CAM_EXPECT(!m[5].spindleOn);  // M19 orients (stops) the spindle
  int coolant = 0, orient = 0;
  for (const auto& e : r.value().events) {
    coolant += e.kind == EventKind::kCoolant;
    orient += e.kind == EventKind::kSpindleOrient;
  }
  CAM_EXPECT(coolant == 4 && orient == 1);
  expectRefused("M19 P90.\n", haasTestOptions(), RefusalKind::kUnusedWord, "word 'P' has no meaning", 1);
  expectRefused("M16\n", haasTestOptions(), RefusalKind::kUnsupportedCode, "unsupported M code M16", 1);
  expectRefused("M07\n", haasTestOptions(), RefusalKind::kUnsupportedCode, "unsupported M code M7", 1);
}

// ---------------------------------------------------------------- G04, G103, G187, refused codes

// G04 P: no fraction = ms, fraction = s [WB p.46]; seconds only when dwellPUnits says so.
CAM_TEST(HaasMisc, DwellRecordsP) {
  const std::string prog = "G4 P250\nG04 P1.5\nM30\n";
  auto raw = interpret(prog, haasTestOptions());
  CAM_ASSERT(raw.ok());
  const auto& e = raw.value().events;
  CAM_ASSERT(e.size() == 2);
  CAM_EXPECT(e[0].kind == EventKind::kDwell && e[0].dwellP == 250 && !e[0].dwellPHasDecimal && isNaN(e[0].dwellSeconds));
  CAM_EXPECT(e[1].dwellP == 1.5 && e[1].dwellPHasDecimal && isNaN(e[1].dwellSeconds));
  InterpOptions haas = haasTestOptions();
  changeSettings(haas, {{"dwell_p_without_decimal", setting("milliseconds")}});
  auto h = interpret(prog, haas);
  CAM_ASSERT(h.ok());
  CAM_EXPECT_NEAR(h.value().events[0].dwellSeconds, 0.25, 1e-12);
  CAM_EXPECT_NEAR(h.value().events[1].dwellSeconds, 1.5, 1e-12);
  InterpOptions secs = haasTestOptions();
  changeSettings(secs, {{"dwell_p_without_decimal", setting("seconds")}});
  auto s = interpret(prog, secs);
  CAM_ASSERT(s.ok());
  CAM_EXPECT_NEAR(s.value().events[0].dwellSeconds, 250.0, 1e-12);
  expectRefused("G4 X1.\n", haasTestOptions(), RefusalKind::kCannotVerify, "G04 with axis words", 1);
  expectRefused("G4\n", haasTestOptions(), RefusalKind::kControlAlarm, "G04 needs P", 1);
  expectRefused("G0 X0. Y0. Z1.\nG4 P1. G1 X1. F10\n", haasTestOptions(), RefusalKind::kCannotVerify, "motion G code in the same block", 2);
}

CAM_TEST(HaasMisc, LookAheadAndSmoothnessAccepted) {
  auto r = interpret("G103 P5\nG187 P2\nG0 X0. Y0. Z1.\nM30\n", haasTestOptions());
  CAM_ASSERT(r.ok());
  CAM_EXPECT(r.value().motions.size() == 1);
  CAM_EXPECT(r.value().warnings.size() >= 2 && contains(r.value().warnings[0], "line 1: G103"));
  CAM_EXPECT(contains(r.value().warnings[1], "Setting 85"));
  expectRefused("G103 P20\n", haasTestOptions(), RefusalKind::kControlAlarm, "G103 needs P0..P15", 1);
  expectRefused("G187\n", haasTestOptions(), RefusalKind::kCannotVerify, "G187 is modelled only with P1", 1);
  expectRefused("G187 X1.\n", haasTestOptions(), RefusalKind::kCannotVerify, "G187", 1);
  expectRefused("G187 P1 E0.01\n", haasTestOptions(), RefusalKind::kUnsupportedWord, "unsupported word 'E'", 1);
}

CAM_TEST(HaasMisc, RefusedGCodes) {
  for (const char* code : {"G60 X1.", "G51 P2.", "G68 R30.", "G44 H1 Z1.", "G50", "G69", "G150", "G05.1"})
    expectRefused(std::string("G0 X0. Y0. Z10.\n") + code + "\n", haasTestOptions(), RefusalKind::kUnsupportedCode, "unsupported G code", 2);
  for (const char* code : {"G87", "G88"})
    expectRefused(std::string("G0 X0. Y0. Z10.\n") + code + " Z-5. R1. F100.\n", haasTestOptions(), RefusalKind::kUnsupportedCode,
                  "manual retract", 2);
}

// Every I/J/K/R/Q/P/L/H word must be read by something in the block.
CAM_TEST(HaasMisc, UnusedWordsAreRefused) {
  expectRefused("G0 X0. Y0. Z1.\nG1 X2. Q1. F100\n", haasTestOptions(), RefusalKind::kUnusedWord, "word 'Q'", 2);
  expectRefused("G0 X1. R5.\n", haasTestOptions(), RefusalKind::kUnusedWord, "word 'R'", 1);
  expectRefused("G0 X1. L2\n", haasTestOptions(), RefusalKind::kUnusedWord, "word 'L'", 1);
  expectRefused("G0 X0. Y0. Z10.\nG81 X1. Y1. Z-1. R1. Q1. F100\n", haasTestOptions(), RefusalKind::kUnusedWord, "word 'Q'", 2);
  expectRefused("G0 X0. Y0. Z10.\nG81 X1. Y1. Z-1. R1. P1. F100\n", haasTestOptions(), RefusalKind::kUnusedWord, "word 'P'", 2);
  expectRefused("G0 X1. H1\n", haasTestOptions(), RefusalKind::kCannotVerify, "H word without G43", 1);
  expectRefused("G0 X0. Y0. Z1.\nG43 Z1.\n", haasTestOptions(), RefusalKind::kToolLengthNoH, "G43 without an H word", 2);
  expectRefused("G0 X0. Y0. Z1.\nG43\n", haasTestOptions(), RefusalKind::kToolLengthNoH, "G43 without an H word (cannot verify)", 2);
}

// ---------------------------------------------------------------- per-motion state

CAM_TEST(HaasState, LengthCompDRegisterIncrementalAndWorkOffsets) {
  auto r = interpret(
      "T2 M06\n"                      // 1
      "G90 G55 G0 X0. Y0. Z50. S100 M03\n" // 2
      "G43 H02 Z25. D7\n"            // 3
      "G91 G0 X1.\n"                 // 4
      "G90 G49 G0 Z30.\n"            // 5
      "G110 G0 X2.\n"                // 6
      "G129 G0 X3.\n"                // 7
      "M30\n", haasTestOptions());
  CAM_ASSERT(r.ok());
  const auto& m = r.value().motions;
  CAM_ASSERT(m.size() == 6);
  CAM_EXPECT(!m[0].lengthComp && m[0].hRegister == -1 && m[0].wcs == "G55" && !m[0].incremental);
  CAM_EXPECT(m[1].lengthComp && m[1].hRegister == 2 && m[1].dRegister == 7);
  CAM_EXPECT(m[2].incremental && m[2].lengthComp && nearlyEqual(m[2].to, Vec3{1, 0, 25}, 1e-12));
  CAM_EXPECT(!m[3].lengthComp && m[3].hRegister == -1 && !m[3].incremental);
  CAM_EXPECT(m[4].wcs == "G154 P1");   // G110-G129 = G154 P1-P20 [WB p.43]
  CAM_EXPECT(m[5].wcs == "G154 P20");
  for (const auto& x : m) CAM_EXPECT(!x.g28Block && !x.g53Block && !x.machineCoords && x.offsetChanges == 0);
}

// G154 was a five-axis tapping cycle before software 12.02 [WB p.43]: only with the option.
CAM_TEST(HaasState, G154NeedsTheSoftwareVersion) {
  expectRefused("G154 P7 G0 X0. Y0. Z1.\n", haasTestOptions(), RefusalKind::kNeedsMachineSetting, "software 12.02", 1);
  InterpOptions opt = haasTestOptions();
  changeSettings(opt, {{"g154_selects_work_offset", setting(true)}});
  auto r = interpret("G154 P7 G0 X0. Y0. Z1.\nM30\n", opt);
  CAM_ASSERT(r.ok());
  CAM_EXPECT(r.value().motions[0].wcs == "G154 P7");
  expectRefused("G154 P100 G0 X0.\n", opt, RefusalKind::kControlAlarm, "G154 needs P1..P99", 1);
  expectRefused("G154 G0 X0.\n", opt, RefusalKind::kControlAlarm, "G154 needs P1..P99", 1);
}

// ---------------------------------------------------------------- G28 and G53

// "G28 G91 Z0." and "G91 G28 Z0." both go straight up to Z home (intermediate point = the
// current point) [WB p.47]; G91 stays active afterwards.
CAM_TEST(HaasHome, G28IncrementalBothOrders) {
  for (const char* g28 : {"G28 G91 Z0.", "G91 G28 Z0."}) {
    auto r = interpret(std::string("G90 G0 X10. Y20. Z5.\n") + g28 + "\nG90\nM30\n", haasTestOptions());
    CAM_ASSERT(r.ok());
    const auto& m = r.value().motions;
    CAM_ASSERT(m.size() == 2);
    CAM_EXPECT(m[1].kind == MotionKind::kHome && m[1].line == 2 && m[1].g28Block && m[1].incremental);
    CAM_EXPECT(nearlyEqual(m[1].from, Vec3{10, 20, 5}, 1e-12));
    CAM_EXPECT(m[1].to.x == 10 && m[1].to.y == 20 && isNaN(m[1].to.z));
  }
  // G90: through the absolute intermediate point Z20, then home.
  auto a = interpret("G90 G0 X10. Y20. Z5.\nG28 Z20.\nM30\n", haasTestOptions());
  CAM_ASSERT(a.ok());
  const double nan = std::nan("");
  expectMotions(a.value().motions, 1, {{MotionKind::kRapid, {10, 20, 20}}, {MotionKind::kHome, {10, 20, nan}}});
  CAM_EXPECT(a.value().motions[1].g28Block && a.value().motions[2].g28Block);
  // No axis words: every axis straight home.
  auto all = interpret("G90 G0 X10. Y20. Z5.\nG28\nM30\n", haasTestOptions());
  CAM_ASSERT(all.ok());
  const auto& h = all.value().motions.back();
  CAM_EXPECT(h.kind == MotionKind::kHome && isNaN(h.to.x) && isNaN(h.to.y) && isNaN(h.to.z));
  expectRefused("G90 G0 X0. Y0. Z10.\nG81 Z-1. R1. F100\nG28 G91 Z0.\n", haasTestOptions(), RefusalKind::kCannotVerify,
                "G28 while a canned cycle is active", 3);
}

// Machine home in program coordinates after G28 (InterpOptions::homeWorkOffsets,
// homeG52AtStart, g28LengthOffset). G54 = (-350, -200, -400), H1 = 95, H2 = 90, G52 at start 0.
// Program position of machine zero: 0 - G54 = (350, 200, 400) without H; Z 400 - 95 = 305 with H1.
// Whether G28 cancels G43 (the dialect's cancels_length_offset): unset, true, false.
enum class G28LengthOffset { kUnset, kCancels, kKeeps };

InterpOptions homeOptions(G28LengthOffset g28) {
  InterpOptions o = haasTestOptions();
  o.homeWorkOffsets = {{"G54", {-350, -200, -400}}};
  o.homeG52AtStart = Vec3{0, 0, 0};
  o.homeLengthOffsets = {{1, 95.0}, {2, 90.0}};
  changeSettings(o, {{"g28_cancels_length_offset", g28 == G28LengthOffset::kUnset ? unsetSetting()
                                                     : setting(g28 == G28LengthOffset::kCancels)}});
  return o;
}

CAM_TEST(HaasHome, G28PlacesMachineHomeInProgramCoordinates) {
  const std::string prog = "G90 G54 G0 X10. Y20. Z5.\nG91 G28 Z0.\nG28 X0. Y0.\nG0 X5. Y-5. Z-10.\nM30\n";
  auto r = interpret(prog, homeOptions(G28LengthOffset::kCancels));
  CAM_ASSERT(r.ok());
  const auto& m = r.value().motions;
  CAM_ASSERT(m.size() == 4);
  CAM_EXPECT(m[1].kind == MotionKind::kHome && nearlyEqual(m[1].to, Vec3{10, 20, 400}, 1e-12));
  CAM_EXPECT(m[2].kind == MotionKind::kHome && nearlyEqual(m[2].to, Vec3{350, 200, 400}, 1e-12));
  // G91 words after G28 are placed from machine home.
  CAM_EXPECT(nearlyEqual(m[3].from, Vec3{350, 200, 400}, 1e-12) && nearlyEqual(m[3].to, Vec3{355, 195, 390}, 1e-12));
  // G28 without axis words: every axis; G52 at start and a G52 shift are part of the mapping.
  InterpOptions o = homeOptions(G28LengthOffset::kCancels);
  o.homeG52AtStart = Vec3{1, 2, 3};
  changeSettings(o, {{"coordinate_system", setting("persistent_through_reset")}});
  o.allowOffsetChanges = true;
  auto all = interpret("G90 G54 G0 X10. Y20. Z5.\nG52 X10.\nG28\nM30\n", o);
  CAM_ASSERT(all.ok());
  CAM_EXPECT(nearlyEqual(all.value().motions.back().to, Vec3{350 - 1 - 10, 200 - 2, 400 - 3}, 1e-12));
  // G10 L2 on the active work offset is applied before G28 (absolute, then incremental).
  InterpOptions g10 = homeOptions(G28LengthOffset::kCancels);
  g10.allowOffsetChanges = true;
  auto c = interpret("G90 G54 G0 X10. Y20. Z5.\nG10 L2 P1 Z-410.\nG91 G10 L2 P1 Z5.\nG28 Z0.\nM30\n", g10);
  CAM_ASSERT(c.ok());
  CAM_EXPECT_NEAR(c.value().motions.back().to.z, 405.0, 1e-12);
  // Without the job values the home position stays unknown, as before.
  auto none = interpret(prog, haasTestOptions());
  CAM_ASSERT(none.ok());
  CAM_EXPECT(isNaN(none.value().motions[1].to.z) && isNaN(none.value().motions.back().to.x));
  InterpOptions noG52 = homeOptions(G28LengthOffset::kCancels);
  noG52.homeG52AtStart.reset();
  auto u = interpret(prog, noG52);
  CAM_ASSERT(u.ok());
  CAM_EXPECT(isNaN(u.value().motions[1].to.z));
  InterpOptions otherWcs = homeOptions(G28LengthOffset::kCancels);
  auto w = interpret("G90 G55 G0 X10. Y20. Z5.\nG91 G28 Z0.\nM30\n", otherWcs);
  CAM_ASSERT(w.ok());
  CAM_EXPECT(isNaN(w.value().motions.back().to.z));  // G55 not given
}

// g28LengthOffset: G28 with G43 active. kCancels: G43 is off after the G28 block (the home motion
// keeps it). kKeeps: H stays in the Z mapping. kUnset: Z after G28 is not known, and nothing
// that places Z runs until G43 or G49 sets the state again.
CAM_TEST(HaasHome, G28AndToolLengthOffset) {
  const std::string prog = "G90 G54 G0 X10. Y20.\nG43 H01 Z5.\nG91 G28 Z0.\nG43 H02 Z5.\nM30\n";
  auto c = interpret(prog, homeOptions(G28LengthOffset::kCancels));
  CAM_ASSERT(c.ok());
  const auto& m = c.value().motions;
  CAM_ASSERT(m.size() == 4);
  CAM_EXPECT(m[2].kind == MotionKind::kHome && m[2].lengthComp && m[2].hRegister == 1);
  CAM_EXPECT_NEAR(m[2].to.z, 400.0, 1e-12);
  CAM_EXPECT(m[3].lengthComp && m[3].hRegister == 2);
  CAM_EXPECT_NEAR(m[3].from.z, 400.0, 1e-12);
  CAM_EXPECT_NEAR(m[3].to.z, 405.0, 1e-12);
  auto afterCancel = interpret("G90 G54 G0 X10. Y20.\nG43 H01 Z5.\nG91 G28 Z0.\nG90 G0 X0.\nM30\n",
                               homeOptions(G28LengthOffset::kCancels));
  CAM_ASSERT(afterCancel.ok());
  CAM_EXPECT(!afterCancel.value().motions.back().lengthComp && afterCancel.value().motions.back().hRegister == -1);

  // G28 X/Y only, G43 H1 cancelled: Z did not move, so its program Z is H1 (95) higher.
  auto xy = interpret("G90 G54 G0 X10. Y20.\nG43 H01 Z5.\nG28 X0.\nG91 G0 Z1.\nM30\n",
                      homeOptions(G28LengthOffset::kCancels));
  CAM_ASSERT(xy.ok());
  CAM_EXPECT_NEAR(xy.value().motions.back().from.z, 100.0, 1e-12);
  CAM_EXPECT_NEAR(xy.value().motions.back().to.z, 101.0, 1e-12);

  auto k = interpret(prog, homeOptions(G28LengthOffset::kKeeps));
  CAM_ASSERT(k.ok());
  CAM_EXPECT_NEAR(k.value().motions[2].to.z, 305.0, 1e-12);  // 400 - H1 95
  CAM_EXPECT(k.value().motions[3].lengthComp);

  // kUnset: Z unknown after G28 Z; a Z move before G43/G49 is refused; X/Y moves are not.
  auto u = interpret(prog, homeOptions(G28LengthOffset::kUnset));
  CAM_ASSERT(u.ok());
  CAM_EXPECT(isNaN(u.value().motions[2].to.z) && isNaN(u.value().motions[3].to.z));
  expectRefused("G90 G54 G0 X10. Y20.\nG43 H01 Z5.\nG91 G28 Z0.\nG90 G0 X0.\nZ10.\n",
                homeOptions(G28LengthOffset::kUnset), RefusalKind::kNeedsMachineSetting,
                "g28_cancels_length_offset", 5);
  expectRefused("G90 G54 G0 X10. Y20.\nG43 H01 Z5.\nG28 X0.\nG81 X1. Y1. Z-1. R1. F100.\n",
                homeOptions(G28LengthOffset::kUnset), RefusalKind::kNeedsMachineSetting,
                "g28_cancels_length_offset", 4);
  auto g49 = interpret("G90 G54 G0 X10. Y20.\nG43 H01 Z5.\nG91 G28 Z0.\nG49\nG90 G0 Z10.\nM30\n",
                       homeOptions(G28LengthOffset::kUnset));
  CAM_ASSERT(g49.ok());
  // Without G43 active G28 changes nothing about the length state, so home is known.
  auto noH = interpret("G90 G54 G0 X10. Y20. Z5.\nG91 G28 Z0.\nM30\n", homeOptions(G28LengthOffset::kUnset));
  CAM_ASSERT(noH.ok());
  CAM_EXPECT_NEAR(noH.value().motions.back().to.z, 400.0, 1e-12);
}

// G53: non-modal machine-coordinate rapid [WB p.48], reported with machineCoords; refused
// until the caller says the machine simulator places it.
CAM_TEST(HaasHome, G53MachineCoordinates) {
  const std::string prog = "G90 G0 X10. Y20. Z5.\nG53 G49 Z0.\nG53 X-100. Y-50.\nG0 X1. Y2. Z3.\nM30\n";
  expectRefused(prog, haasTestOptions(), RefusalKind::kNotEnabled, "G53 machine-coordinate move", 2);
  InterpOptions opt = haasTestOptions();
  opt.allowMachineCoordinateMoves = true;
  auto r = interpret(prog, opt);
  CAM_ASSERT(r.ok());
  const auto& m = r.value().motions;
  CAM_ASSERT(m.size() == 4);
  CAM_EXPECT(m[1].kind == MotionKind::kRapid && m[1].machineCoords && m[1].g53Block);
  CAM_EXPECT(nearlyEqual(m[1].from, Vec3{10, 20, 5}, 1e-12));
  CAM_EXPECT(m[1].to.x == 10 && m[1].to.y == 20 && isNaN(m[1].to.z));
  CAM_EXPECT(isNaN(m[1].machineTo.x) && isNaN(m[1].machineTo.y) && m[1].machineTo.z == 0.0);
  CAM_EXPECT(isNaN(m[2].to.x) && isNaN(m[2].to.y) && isNaN(m[2].to.z));
  CAM_EXPECT(m[2].machineTo.x == -100.0 && m[2].machineTo.y == -50.0 && isNaN(m[2].machineTo.z));
  CAM_EXPECT(!m[3].machineCoords && !m[3].g53Block && nearlyEqual(m[3].to, Vec3{1, 2, 3}, 1e-12));
  // Inch program: machine coordinates scale too.
  InterpOptions inch = opt;
  changeSettings(inch, {{"power_up_units", setting("inch")}});
  auto in = interpret("G20 G90 G0 X1. Y1. Z1.\nG53 Z-1.\nM30\n", inch);
  CAM_ASSERT(in.ok());
  CAM_EXPECT_NEAR(in.value().motions[1].machineTo.z, -25.4, 1e-12);
  // Refusals.
  expectRefused("G0 X0. Y0. Z5.\nG43 H1 Z5.\nG53 Z0.\n", opt, RefusalKind::kNeedsMachineSetting,
                "tool length compensation active", 3);
  expectRefused("G0 X0. Y0. Z5.\nG91 G53 Z0.\n", opt, RefusalKind::kCannotVerify, "G53 in G91", 2);
  expectRefused("G0 X0. Y0. Z5.\nG53 G1 Z0. F100\n", opt, RefusalKind::kCannotVerify, "only as a rapid", 2);
  expectRefused("G0 X0. Y0. Z5.\nG53\n", opt, RefusalKind::kControlAlarm, "G53 without axis words", 2);
  expectRefused("G0 X0. Y0. Z5.\nG53 G28 Z0.\n", opt, RefusalKind::kCannotVerify, "more than one of", 2);
}

// ---------------------------------------------------------------- canned cycles

CAM_TEST(HaasCycles, G85G86G89Boring) {
  // G85: feed in, feed out to R, rapid to the initial level (G98).
  auto g85 = interpret("G90 G0 X0. Y0. Z10. S500 M03\nG98 G85 X5. Y5. Z-4. R2. F100\nG80\nM30\n", haasTestOptions());
  CAM_ASSERT(g85.ok());
  expectMotions(g85.value().motions, 1,
                {{MotionKind::kRapid, {5, 5, 10}}, {MotionKind::kRapid, {5, 5, 2}}, {MotionKind::kLinear, {5, 5, -4}, 100},
                 {MotionKind::kLinear, {5, 5, 2}, 100}, {MotionKind::kRapid, {5, 5, 10}}});
  CAM_EXPECT(g85.value().motions[3].cycleCode == 85);
  // G86: feed in, spindle stop, rapid out; the spindle is running again after the cycle.
  auto g86 = interpret("G90 G0 X0. Y0. Z10. S500 M03\nG0 Z11.\nG98 G86 X5. Y5. Z-4. R2. F100\nG0 Z12.\nM30\n", haasTestOptions());
  CAM_ASSERT(g86.ok());
  const auto& m86 = g86.value().motions;
  expectMotions(m86, 2,
                {{MotionKind::kRapid, {5, 5, 11}}, {MotionKind::kRapid, {5, 5, 2}}, {MotionKind::kLinear, {5, 5, -4}, 100},
                 {MotionKind::kRapid, {5, 5, 11}}, {MotionKind::kRapid, {5, 5, 12}}});
  CAM_EXPECT(m86[4].spindleOn && !m86[5].spindleOn && m86[6].spindleOn);
  // G89 G99: feed in, dwell P, feed out to R (the retract level, so no rapid after).
  auto g89 = interpret("G90 G0 X0. Y0. Z10.\nG99 G89 X5. Y5. Z-4. R2. P0.5 F100\nG80\nM30\n", haasTestOptions());
  CAM_ASSERT(g89.ok());
  expectMotions(g89.value().motions, 1,
                {{MotionKind::kRapid, {5, 5, 10}}, {MotionKind::kRapid, {5, 5, 2}}, {MotionKind::kLinear, {5, 5, -4}, 100},
                 {MotionKind::kLinear, {5, 5, 2}, 100}});
  CAM_ASSERT(g89.value().events.size() == 1);
  CAM_EXPECT(g89.value().events[0].kind == EventKind::kDwell && g89.value().events[0].dwellP == 0.5 &&
             g89.value().events[0].motionIndex == 4);
}

// G74: the cycle starts the spindle itself, CCW in and CW out [WB p.92].
CAM_TEST(HaasCycles, G74LeftHandTap) {
  auto r = interpret("G90 G0 X0. Y0. Z10. S300\nG99 G74 X5. Y5. Z-6. R2. F300\nG80\nM30\n", haasTestOptions());
  CAM_ASSERT(r.ok());
  const auto& m = r.value().motions;
  expectMotions(m, 1, {{MotionKind::kRapid, {5, 5, 10}}, {MotionKind::kRapid, {5, 5, 2}},
                       {MotionKind::kLinear, {5, 5, -6}, 300}, {MotionKind::kLinear, {5, 5, 2}, 300}});
  CAM_EXPECT(m[3].spindleOn && m[3].spindleDirection == -1);
  CAM_EXPECT(m[4].spindleOn && m[4].spindleDirection == 1);
  expectRefused("G0 X0. Y0. Z10.\nG74 X5. Y5. Z-6. R2. J5. F300\n", haasTestOptions(), RefusalKind::kUnusedWord, "word 'J'", 2);
}

// G76 [WB p.93]: bore in, dwell, stop, shift Q in the Setting 27 direction (X- on the shop's
// control), rapid out, shift back, spindle on.
CAM_TEST(HaasCycles, G76FineBore) {
  const std::string prog = "G90 G0 X0. Y0. Z10. S800 M03\nG98 G76 X5. Y5. Z-4. R2. P0.2 Q0.5 F50\nG80\nM30\n";
  expectRefused(prog, haasTestOptions(), RefusalKind::kNeedsMachineSetting, "Setting 27", 2);
  InterpOptions opt = haasTestOptions();
  changeSettings(opt, {{"g76_g77_shift", setting("x_minus")}});
  auto r = interpret(prog, opt);
  CAM_ASSERT(r.ok());
  const auto& m = r.value().motions;
  expectMotions(m, 1,
                {{MotionKind::kRapid, {5, 5, 10}}, {MotionKind::kRapid, {5, 5, 2}}, {MotionKind::kLinear, {5, 5, -4}, 50},
                 {MotionKind::kRapid, {4.5, 5, -4}}, {MotionKind::kRapid, {4.5, 5, 10}}, {MotionKind::kRapid, {5, 5, 10}}});
  CAM_EXPECT(m[3].spindleOn && !m[4].spindleOn && !m[5].spindleOn && !m[6].spindleOn);
  CAM_ASSERT(r.value().events.size() == 1 && r.value().events[0].motionIndex == 4);
  // Y+ direction.
  changeSettings(opt, {{"g76_g77_shift", setting("y_plus")}});
  auto y = interpret(prog, opt);
  CAM_ASSERT(y.ok());
  CAM_EXPECT(nearlyEqual(y.value().motions[4].to, Vec3{5, 5.5, -4}, 1e-12));
  // I/J give the shift directly (no Setting 27 needed) [WB p.93].
  auto ij = interpret("G90 G0 X0. Y0. Z10. S800 M03\nG99 G76 X5. Y5. Z-4. R2. I-0.25 F50\nG80\nM30\n", haasTestOptions());
  CAM_ASSERT(ij.ok());
  expectMotions(ij.value().motions, 1,
                {{MotionKind::kRapid, {5, 5, 10}}, {MotionKind::kRapid, {5, 5, 2}}, {MotionKind::kLinear, {5, 5, -4}, 50},
                 {MotionKind::kRapid, {4.75, 5, -4}}, {MotionKind::kRapid, {4.75, 5, 2}}, {MotionKind::kRapid, {5, 5, 2}}});
  expectRefused("G0 X0. Y0. Z10.\nG76 X5. Y5. Z-4. R2. F50\n", opt, RefusalKind::kControlAlarm, "needs a shift", 2);
  expectRefused("G0 X0. Y0. Z10.\nG76 X5. Y5. Z-4. R2. Q1. I1. F50\n", opt, RefusalKind::kCannotVerify, "both as Q and as I/J", 2);
}

// Motion::spindleOriented: the spindle stands at its oriented position after M19 and on the
// G76/G77 moves made with the oriented stop; not after M05, M06 or G86's stop, nor while it
// turns. (The machine model needs it to place a boring bar's insert.)
CAM_TEST(HaasMCodes, SpindleOrientedState) {
  auto r = interpret("G90 G0 X0. Y0. Z10. S800 M03\nM19\nG0 X1.\nM05\nG0 X2.\nM19\nG0 X3.\nM03\nG0 X4.\nM19\nT1 M06\nG0 X5.\nM30\n", haasTestOptions());
  CAM_ASSERT(r.ok());
  const auto& m = r.value().motions;
  CAM_ASSERT(m.size() == 6);
  CAM_EXPECT(!m[0].spindleOriented);                                   // before M03 took effect: stopped, angle unknown
  CAM_EXPECT(m[1].spindleOriented && !m[1].spindleOn);                 // after M19
  CAM_EXPECT(!m[2].spindleOriented);                                   // M05: angle not kept
  CAM_EXPECT(m[3].spindleOriented);                                    // M19 again
  CAM_EXPECT(!m[4].spindleOriented && m[4].spindleOn);                 // M03
  CAM_EXPECT(!m[5].spindleOriented);                                   // M19 then M06
  // M19 P (orient to an angle) is not modelled: refused, never read as the plain orientation.
  CAM_EXPECT(!interpret("G90 G0 X0. Y0. Z10.\nM19 P90.\nM30\n", haasTestOptions()).ok());
  InterpOptions opt = haasTestOptions();
  changeSettings(opt, {{"g76_g77_shift", setting("x_minus")}});
  // G76: the shift, the retract and the shift back are oriented; the bore is not.
  auto g76 = interpret("G90 G0 X0. Y0. Z10. S800 M03\nG98 G76 X5. Y5. Z-4. R2. Q0.5 F50\nG80\nG0 X0.\nM30\n", opt);
  CAM_ASSERT(g76.ok());
  const auto& b = g76.value().motions;
  CAM_ASSERT(b.size() == 8);
  for (int k : {0, 1, 2, 3, 7}) CAM_EXPECT(!b[static_cast<std::size_t>(k)].spindleOriented);
  for (int k : {4, 5, 6}) CAM_EXPECT(b[static_cast<std::size_t>(k)].spindleOriented);
  // G77: both shifted passes oriented, the bore up not.
  auto g77 = interpret("G90 G0 X0. Y0. Z10. S800 M03\nG98 G77 X5. Y5. Z-3. R-8. Q0.6 F50\nG80\nM30\n", opt);
  CAM_ASSERT(g77.ok());
  for (const auto& x : g77.value().motions)
    if (x.fromCycle) CAM_EXPECT(x.spindleOriented == !x.spindleOn);
  // G86 stops the spindle without orienting it.
  auto g86 = interpret("G90 G0 X0. Y0. Z10. S800 M03\nG98 G86 X5. Y5. Z-4. R2. F50\nG80\nM30\n", opt);
  CAM_ASSERT(g86.ok());
  bool stopped = false;
  for (const auto& x : g86.value().motions) {
    stopped = stopped || !x.spindleOn;
    CAM_EXPECT(!x.spindleOriented);
  }
  CAM_EXPECT(stopped);
}

// G77 [WB p.94]: stop, shift, rapid in to R (below the part), shift back, spindle on, bore up
// to Z, stop, shift, rapid out to the initial level, shift back.
CAM_TEST(HaasCycles, G77BackBore) {
  InterpOptions opt = haasTestOptions();
  changeSettings(opt, {{"g76_g77_shift", setting("x_minus")}});
  auto r = interpret("G90 G0 X0. Y0. Z10. S800 M03\nG98 G77 X5. Y5. Z-3. R-8. Q0.6 F50\nG80\nM30\n", opt);
  CAM_ASSERT(r.ok());
  const auto& m = r.value().motions;
  expectMotions(m, 1,
                {{MotionKind::kRapid, {5, 5, 10}}, {MotionKind::kRapid, {4.4, 5, 10}}, {MotionKind::kRapid, {4.4, 5, -8}},
                 {MotionKind::kRapid, {5, 5, -8}}, {MotionKind::kLinear, {5, 5, -3}, 50}, {MotionKind::kRapid, {4.4, 5, -3}},
                 {MotionKind::kRapid, {4.4, 5, 10}}, {MotionKind::kRapid, {5, 5, 10}}});
  CAM_EXPECT(m[1].spindleOn && !m[2].spindleOn && !m[3].spindleOn && !m[4].spindleOn);
  CAM_EXPECT(m[5].spindleOn && !m[6].spindleOn && !m[8].spindleOn);
  expectRefused("G0 X0. Y0. Z10.\nG99 G77 X5. Y5. Z-3. R-8. Q0.6 F50\n", opt, RefusalKind::kCannotVerify, "G77 with G99", 2);
  expectRefused("G0 X0. Y0. Z10.\nG98 G77 X5. Y5. Z-8. R-3. Q0.6 F50\n", opt, RefusalKind::kControlAlarm, "Z must be above R", 2);
  expectRefused("G0 X0. Y0. Z10.\nG98 G77 X5. Y5. Z-3. R-8. Q0.6 F50\n", haasTestOptions(), RefusalKind::kNeedsMachineSetting, "Setting 27", 2);
}

// G83 with I/J/K [WB p.75]: first peck I, each next one J less, never less than K. Setting 22
// (0.254) re-approach clearance, Setting 52 = 0. Pecks from R2: 4 -> -2, 3 -> -5, 2 -> -7,
// 1.5 -> -8.5, 1.5 -> -10.
CAM_TEST(HaasCycles, PeckIJK) {
  InterpOptions opt = haasTestOptions();
  changeSettings(opt, {{"g83_clearance", setting(0.254)}});
  auto r = interpret("G90 G0 X0. Y0. Z10.\nG99 G83 X0. Y0. Z-10. R2. I4. J1. K1.5 P0.3 F100\nG80\nM30\n", opt);
  CAM_ASSERT(r.ok());
  std::vector<double> feeds;
  for (const auto& m : r.value().motions)
    if (m.kind == MotionKind::kLinear) feeds.push_back(m.to.z);
  const std::vector<double> want{-2, -5, -7, -8.5, -10};
  CAM_ASSERT(feeds.size() == want.size());
  for (std::size_t i = 0; i < want.size(); ++i) CAM_EXPECT_NEAR(feeds[i], want[i], 1e-12);
  expectMotions(r.value().motions, 1,
                {{MotionKind::kRapid, {0, 0, 2}},      {MotionKind::kLinear, {0, 0, -2}},     {MotionKind::kRapid, {0, 0, 2}},
                 {MotionKind::kRapid, {0, 0, -1.746}}, {MotionKind::kLinear, {0, 0, -5}},     {MotionKind::kRapid, {0, 0, 2}},
                 {MotionKind::kRapid, {0, 0, -4.746}}, {MotionKind::kLinear, {0, 0, -7}},     {MotionKind::kRapid, {0, 0, 2}},
                 {MotionKind::kRapid, {0, 0, -6.746}}, {MotionKind::kLinear, {0, 0, -8.5}},   {MotionKind::kRapid, {0, 0, 2}},
                 {MotionKind::kRapid, {0, 0, -8.246}}, {MotionKind::kLinear, {0, 0, -10}},    {MotionKind::kRapid, {0, 0, 2}}});
  CAM_ASSERT(r.value().events.size() == 1);  // P dwell at the bottom
  CAM_EXPECT(r.value().events[0].motionIndex == 15);
  // G73 with I/J/K and the Setting 22 chip-break retract: 3 -> -1, 2 -> -3, 1.5 -> -4.5, 1.5 -> -6.
  InterpOptions g73 = haasTestOptions();
  changeSettings(g73, {{"g73_retract", setting(0.254)}});
  auto c = interpret("G90 G0 X0. Y0. Z10.\nG99 G73 X0. Y0. Z-6. R2. I3. J1. K1.5 F100\nG80\nM30\n", g73);
  CAM_ASSERT(c.ok());
  expectMotions(c.value().motions, 1,
                {{MotionKind::kRapid, {0, 0, 2}}, {MotionKind::kLinear, {0, 0, -1}}, {MotionKind::kRapid, {0, 0, -0.746}},
                 {MotionKind::kLinear, {0, 0, -3}}, {MotionKind::kRapid, {0, 0, -2.746}}, {MotionKind::kLinear, {0, 0, -4.5}},
                 {MotionKind::kRapid, {0, 0, -4.246}}, {MotionKind::kLinear, {0, 0, -6}}, {MotionKind::kRapid, {0, 0, 2}}});
  expectRefused("G0 X0. Y0. Z10.\nG83 X0. Y0. Z-10. R2. I4. J1. F100\n", haasTestOptions(), RefusalKind::kCannotVerify, "given together", 2);
  expectRefused("G0 X0. Y0. Z10.\nG83 X0. Y0. Z-10. R2. I4. J1. K1. Q2. F100\n", haasTestOptions(), RefusalKind::kCannotVerify, "Q together with I/J/K", 2);
  expectRefused("G0 X0. Y0. Z10.\nG83 X0. Y0. Z-10. R2. I0. J1. K1. F100\n", haasTestOptions(), RefusalKind::kControlAlarm, "I > 0", 2);
}

CAM_TEST(HaasCycles, CycleBlockRules) {
  // L0: defined, no hole [WB p.70]; then a hole at the next position.
  auto l0 = interpret("G90 G0 X0. Y0. Z10.\nG99 G81 Z-3. R2. F100 L0\nX5. Y5.\nG80\nM30\n", haasTestOptions());
  CAM_ASSERT(l0.ok());
  const auto bottoms = cycleBottoms(l0.value(), -3);
  CAM_ASSERT(bottoms.size() == 1);
  CAM_EXPECT(nearlyEqual(bottoms[0], Vec3{5, 5, -3}, 1e-12));
  expectRefused("G0 X0. Y0. Z10.\nG81 X5. Y5. Z-3. R2. F100 L0\n", haasTestOptions(), RefusalKind::kCannotVerify, "L0 with X/Y", 2);
  expectRefused("G0 X0. Y0. Z10.\nG81 X5. Y5. Z-3. R2. F100 L3\n", haasTestOptions(), RefusalKind::kCannotVerify, "L0/L1", 2);
  // A Z-only block in an active cycle: whether the control drills again is not documented.
  expectRefused("G0 X0. Y0. Z10.\nG81 X5. Y5. Z-3. R2. F100\nZ-4.\n", haasTestOptions(), RefusalKind::kCannotVerify, "Z/R-only block", 3);
  // Cycles outside G17, and cycle words reset by G80 (Z and R must be given again).
  expectRefused("G0 X0. Y0. Z10.\nG18 G81 X5. Y5. Z-3. R2. F100\n", haasTestOptions(), RefusalKind::kCannotVerify, "outside G17", 2);
  expectRefused("G0 X0. Y0. Z10.\nG81 X5. Y5. Z-3. R2. F100\nG80\nG81 X6. Y6.\n", haasTestOptions(), RefusalKind::kControlAlarm, "needs Z and R", 4);
  // G00 cancels the cycle [WB p.17]: the X move after it is a plain rapid.
  auto g0 = interpret("G90 G0 X0. Y0. Z10.\nG81 X5. Y5. Z-3. R2. F100\nG0 X20.\nM30\n", haasTestOptions());
  CAM_ASSERT(g0.ok());
  CAM_EXPECT(!g0.value().motions.back().fromCycle && g0.value().motions.back().to.x == 20);
}

// ---------------------------------------------------------------- bolt-hole patterns

// G70 [WB p.95-96]: L holes evenly on a circle of radius I about the current point, the first at
// J degrees from 3 o'clock, CCW. Centre (10,20), I5, J0, L4: (15,20) (10,25) (5,20) (10,15).
CAM_TEST(HaasPatterns, BoltHoleCircleAfterL0) {
  auto r = interpret("G90 G0 X10. Y20. Z10.\nG99 G81 Z-3. R2. F100 L0\nG70 I5. J0. L4\nG80\nM30\n", haasTestOptions());
  CAM_ASSERT(r.ok());
  const auto& m = r.value().motions;
  expectMotions(m, 1,
                {{MotionKind::kRapid, {15, 20, 10}}, {MotionKind::kRapid, {15, 20, 2}}, {MotionKind::kLinear, {15, 20, -3}},
                 {MotionKind::kRapid, {15, 20, 2}},  {MotionKind::kRapid, {10, 25, 2}}, {MotionKind::kLinear, {10, 25, -3}},
                 {MotionKind::kRapid, {10, 25, 2}},  {MotionKind::kRapid, {5, 20, 2}},  {MotionKind::kLinear, {5, 20, -3}},
                 {MotionKind::kRapid, {5, 20, 2}},   {MotionKind::kRapid, {10, 15, 2}}, {MotionKind::kLinear, {10, 15, -3}},
                 {MotionKind::kRapid, {10, 15, 2}}});
  for (std::size_t i = 1; i < m.size(); ++i) CAM_EXPECT(m[i].patternCode == 70 && m[i].cycleCode == 81 && m[i].line == 3);
  // The cycle and the pattern in one block: no hole at the centre [WB p.96]; L is the pattern's.
  auto one = interpret("G90 G0 X10. Y20. Z10.\nG99 G81 Z-3. R2. F100 G70 I5. J0. L4\nG80\nM30\n", haasTestOptions());
  CAM_ASSERT(one.ok());
  CAM_EXPECT(cycleBottoms(one.value(), -3).size() == 4);
  // A negative J turns the start clockwise: J-90 starts at 6 o'clock.
  auto neg = interpret("G90 G0 X10. Y20. Z10.\nG99 G81 Z-3. R2. F100 L0\nG70 I5. J-90. L2\nG80\nM30\n", haasTestOptions());
  CAM_ASSERT(neg.ok());
  const auto nb = cycleBottoms(neg.value(), -3);
  CAM_ASSERT(nb.size() == 2);
  CAM_EXPECT(nearlyEqual(nb[0], Vec3{10, 15, -3}, 1e-9) && nearlyEqual(nb[1], Vec3{10, 25, -3}, 1e-9));
}

// G71 [WB p.97]: radius I, first hole at J, K degrees between holes. I10 J15 K30 L3 about the
// origin: angles 15, 45, 75 degrees.
CAM_TEST(HaasPatterns, BoltHoleArc) {
  auto r = interpret("G90 G0 X0. Y0. Z10.\nG98 G81 Z-3. R2. F100 L0\nG71 I10. J15. K30. L3\nG80\nM30\n", haasTestOptions());
  CAM_ASSERT(r.ok());
  const auto b = cycleBottoms(r.value(), -3);
  CAM_ASSERT(b.size() == 3);
  for (int i = 0; i < 3; ++i) {
    const double a = (15.0 + 30.0 * i) * std::acos(-1.0) / 180.0;
    CAM_EXPECT(nearlyEqual(b[i], Vec3{10 * std::cos(a), 10 * std::sin(a), -3}, 1e-9));
  }
  // G98: back to the initial level (10) between holes.
  CAM_EXPECT(r.value().motions.back().to.z == 10.0);
}

// G72 [WB p.98]: L holes I apart along J degrees. Where the first hole is needs the option.
CAM_TEST(HaasPatterns, BoltHolesAlongAnAngle) {
  const std::string prog = "G90 G0 X0. Y0. Z10.\nG99 G81 Z-3. R2. F100 L0\nG72 I10. J30. L3\nG80\nM30\n";
  expectRefused(prog, haasTestOptions(), RefusalKind::kNeedsMachineSetting, "G72", 3);
  const double c = std::cos(std::acos(-1.0) / 6), s = 0.5;
  for (const char* first : {"at_start_point", "one_spacing_from_start"}) {
    InterpOptions opt = haasTestOptions({{"g72_first_hole", setting(first)}});
    auto r = interpret(prog, opt);
    CAM_ASSERT(r.ok());
    const auto b = cycleBottoms(r.value(), -3);
    CAM_ASSERT(b.size() == 3);
    const int k0 = std::string(first) == "at_start_point" ? 0 : 1;
    for (int i = 0; i < 3; ++i) CAM_EXPECT(nearlyEqual(b[i], Vec3{10.0 * (i + k0) * c, 10.0 * (i + k0) * s, -3}, 1e-9));
  }
}

CAM_TEST(HaasPatterns, Refusals) {
  expectRefused("G0 X0. Y0. Z10.\nG70 I5. J0. L4\n", haasTestOptions(), RefusalKind::kControlAlarm, "needs an active canned cycle", 2);
  const std::string cyc = "G90 G0 X0. Y0. Z10.\nG99 G81 Z-3. R2. F100 L0\n";
  expectRefused(cyc + "G70 X5. Y5. I5. J0. L4\n", haasTestOptions(), RefusalKind::kCannotVerify, "with X/Y", 3);
  expectRefused(cyc + "G70 I-5. J0. L4\n", haasTestOptions(), RefusalKind::kCannotVerify, "I <= 0", 3);
  expectRefused(cyc + "G70 I5. L4\n", haasTestOptions(), RefusalKind::kCannotVerify, "needs I, J and L", 3);
  expectRefused(cyc + "G71 I5. J0. L4\n", haasTestOptions(), RefusalKind::kCannotVerify, "G71 needs K", 3);
  expectRefused(cyc + "G70 I5. J0. L0\n", haasTestOptions(), RefusalKind::kControlAlarm, "positive integer", 3);
  expectRefused(cyc + "G70 I5. J0. K3. L4\n", haasTestOptions(), RefusalKind::kUnusedWord, "word 'K'", 3);
  expectRefused(cyc + "G91 G70 I5. J0. L4\n", haasTestOptions(), RefusalKind::kCannotVerify, "G70 in G91", 3);
}

// ---------------------------------------------------------------- G12 / G13

// G13 (CCW) one pass, I only [WB p.49-50]: D1 = 10 diameter, so the tool centre runs on radius
// 15 - 5 = 10 about the centre (50,50). Assumed path: Z at F at the centre, half-circle lead-in
// about (55,50) to (60,50), the full circle as two halves via (40,50), half-circle back to the
// centre about (55,50).
CAM_TEST(HaasPocket, G13OnePass) {
  const std::string prog = "G90 G0 X50. Y50. Z2.\nG13 Z-5. I15. D1 F200\nG0 Z10.\nM30\n";
  InterpOptions opt = haasTestOptions();
  expectRefused(prog, opt, RefusalKind::kNeedsMachineSetting, "circularPocketPath", 2);
  changeSettings(opt, {{"circular_pocket_path", setting("semicircle_lead_in")}});
  expectRefused(prog, opt, RefusalKind::kNeedsMachineSetting, "Setting 40", 2);
  changeSettings(opt, {{"d_offset_measure", setting("diameter")}});
  opt.dOffsets = {{1, 10.0}};
  auto r = interpret(prog, opt);
  CAM_ASSERT(r.ok());
  const auto& m = r.value().motions;
  expectMotions(m, 1,
                {{MotionKind::kLinear, {50, 50, -5}, 200}, {MotionKind::kArc, {60, 50, -5}, 200}, {MotionKind::kArc, {40, 50, -5}, 200},
                 {MotionKind::kArc, {60, 50, -5}, 200},    {MotionKind::kArc, {50, 50, -5}, 200}, {MotionKind::kRapid, {50, 50, 10}}});
  CAM_EXPECT(nearlyEqual(m[2].center, Vec3{55, 50, -5}, 1e-12) && m[2].ccw);
  CAM_EXPECT(nearlyEqual(m[3].center, Vec3{50, 50, -5}, 1e-12) && m[3].ccw);
  CAM_EXPECT(nearlyEqual(m[4].center, Vec3{50, 50, -5}, 1e-12));
  CAM_EXPECT(nearlyEqual(m[5].center, Vec3{55, 50, -5}, 1e-12));
  for (int i = 1; i <= 5; ++i) CAM_EXPECT(m[i].fromCycle && m[i].cycleCode == 13);
  // G12 is the same path clockwise.
  auto cw = interpret("G90 G0 X50. Y50. Z2.\nG12 Z-5. I15. D1 F200\nM30\n", opt);
  CAM_ASSERT(cw.ok());
  for (std::size_t i = 2; i < cw.value().motions.size(); ++i) CAM_EXPECT(!cw.value().motions[i].ccw);
}

// G91 Z with L: the Z step is repeated L times at F [WB p.52]. D0: no compensation, radius = I.
CAM_TEST(HaasPocket, G12IncrementalLoops) {
  InterpOptions opt = haasTestOptions();
  changeSettings(opt, {{"circular_pocket_path", setting("semicircle_lead_in")}});
  auto r = interpret("G90 G0 X0. Y0. Z0.\nG91 G12 Z-2. I8. D0 L3 F100\nG90\nM30\n", opt);
  CAM_ASSERT(r.ok());
  const auto& m = r.value().motions;
  CAM_ASSERT(m.size() == 1 + 3 * 5);
  for (int loop = 0; loop < 3; ++loop) {
    const double z = -2.0 * (loop + 1);
    const std::size_t k = 1 + 5 * loop;
    CAM_EXPECT(m[k].kind == MotionKind::kLinear && nearlyEqual(m[k].to, Vec3{0, 0, z}, 1e-12));
    CAM_EXPECT(nearlyEqual(m[k + 1].to, Vec3{8, 0, z}, 1e-12) && !m[k + 1].ccw);
    CAM_EXPECT(nearlyEqual(m[k + 2].to, Vec3{-8, 0, z}, 1e-12));
    CAM_EXPECT(nearlyEqual(m[k + 4].to, Vec3{0, 0, z}, 1e-12));
  }
  expectRefused("G0 X0. Y0. Z0.\nG13 I8. K20. Q5. D0 F100\n", opt, RefusalKind::kCannotVerify, "K/Q", 2);
  expectRefused("G0 X0. Y0. Z0.\nG13 X5. Y5. I8. D0 F100\n", opt, RefusalKind::kCannotVerify, "with X/Y", 2);
  expectRefused("G0 X0. Y0. Z0.\nG13 I8. F100\n", opt, RefusalKind::kCannotVerify, "without D", 2);
  expectRefused("G0 X0. Y0. Z0.\nG13 Z-1. I8. D0 L2 F100\n", opt, RefusalKind::kCannotVerify, "L > 1 needs G91", 2);
  InterpOptions big = opt;
  changeSettings(big, {{"d_offset_measure", setting("diameter")}});
  big.dOffsets = {{1, 16.0}};
  expectRefused("G0 X0. Y0. Z0.\nG13 I8. D1 F100\n", big, RefusalKind::kControlAlarm, "not larger than the tool radius", 2);
}

// ---------------------------------------------------------------- offsets: G10, G52, G92

CAM_TEST(HaasOffsets, RefusedUnlessEnabled) {
  expectRefused("G10 L2 P1 X10.\n", haasTestOptions(), RefusalKind::kNotEnabled, "G10 changes offsets", 1);
  expectRefused("G52 X10. Y0. Z0.\n", haasTestOptions(), RefusalKind::kNotEnabled, "G52 changes offsets", 1);
  expectRefused("G0 X0. Y0. Z0.\nG92 X10.\n", haasTestOptions(), RefusalKind::kNotEnabled, "G92 changes offsets", 2);
  InterpOptions allow = haasTestOptions();
  allow.allowOffsetChanges = true;
  expectRefused("G52 X10. Y0. Z0.\n", allow, RefusalKind::kNeedsMachineSetting, "Setting 33", 1);
  changeSettings(allow, {{"coordinate_system", setting("fanuc")}});
  expectRefused("G52 X10. Y0. Z0.\n", allow, RefusalKind::kNeedsMachineSetting, "Setting 33", 1);
}

CAM_TEST(HaasOffsets, G10Bookkeeping) {
  InterpOptions opt = haasTestOptions();
  opt.allowOffsetChanges = true;
  auto r = interpret(
      "G90 G0 X1. Y2. Z3.\n"       // 1
      "G10 L2 P2 Y7.\n"         // 2  G55, not active: position unchanged
      "G0 X4.\n"                 // 3
      "G10 L2 P1 X10.\n"        // 4  G54, active: X no longer known
      "G0 Y5.\n"                 // 5
      "G91 G10 L10 P3 R-0.5\n"  // 6  H3 incremental
      "G90 G10 L20 P12 Z-1.\n"  // 7  G154 P12
      "G10 L13 P4 R0.1\n"       // 8  D4 wear
      "M30\n",
      opt);
  CAM_ASSERT(r.ok());
  const auto& c = r.value().offsetChanges;
  CAM_ASSERT(c.size() == 5);
  CAM_EXPECT(c[0].kind == OffsetChangeKind::kWorkOffset && c[0].target == "G55" && c[0].line == 2 && c[0].motionIndex == 1);
  CAM_EXPECT(isNaN(c[0].xyz.x) && c[0].xyz.y == 7.0 && isNaN(c[0].xyz.z) && !c[0].incremental);
  CAM_EXPECT(c[1].target == "G54" && c[1].xyz.x == 10.0 && c[1].motionIndex == 2);
  CAM_EXPECT(c[2].kind == OffsetChangeKind::kToolLength && c[2].target == "H3" && c[2].value == -0.5 && c[2].incremental);
  CAM_EXPECT(c[3].target == "G154 P12" && c[3].xyz.z == -1.0);
  CAM_EXPECT(c[4].kind == OffsetChangeKind::kDiameterWear && c[4].target == "D4");
  const auto& m = r.value().motions;
  CAM_ASSERT(m.size() == 3);
  CAM_EXPECT(nearlyEqual(m[1].to, Vec3{4, 2, 3}, 1e-12) && m[1].offsetChanges == 1);
  CAM_EXPECT(isNaN(m[2].from.x) && isNaN(m[2].to.x) && m[2].to.y == 5.0 && m[2].offsetChanges == 2);
  // A D changed by G10 is not used for compensation; an H in use by G43 cannot be changed.
  InterpOptions comp = compOptions(CompStartup::kTypeA);
  comp.allowOffsetChanges = true;
  expectRefused("G10 L12 P1 R8.\nG0 X0. Y-5. Z0.\nG41 D1 G1 X0. Y0. F100\n", comp, RefusalKind::kCannotVerify,
                "D1 was changed by G10", 3);
  expectRefused("G0 X0. Y0. Z5.\nG43 H2 Z5.\nG10 L10 P2 R100.\n", opt, RefusalKind::kCannotVerify, "while G43 uses it", 3);
  expectRefused("G10 L1 P1 R1.\n", opt, RefusalKind::kCannotVerify, "G10 L1 is not modelled", 1);
  expectRefused("G10 L2 P0 X0.\n", opt, RefusalKind::kCannotVerify, "P1..P6", 1);
  expectRefused("G10 L2 P1\n", opt, RefusalKind::kControlAlarm, "without X, Y or Z", 1);
  expectRefused("G10 L10 P1\n", opt, RefusalKind::kControlAlarm, "needs R", 1);
}

// G52 (Setting 33 HAAS) shifts every work system by the given values [WB p.44]; the tool does not
// move, so its program coordinates change by the difference.
CAM_TEST(HaasOffsets, G52LocalShift) {
  InterpOptions opt = haasTestOptions();
  opt.allowOffsetChanges = true;
  changeSettings(opt, {{"coordinate_system", setting("persistent_through_reset")}});
  auto r = interpret("G90 G0 X10. Y10. Z5.\nG52 X5. Y2. Z0.\nG0 X0. Y0.\nG52 X0.\nG0 Z6.\nG55 G0 X1.\nM30\n", opt);
  CAM_ASSERT(r.ok());
  const auto& m = r.value().motions;
  CAM_ASSERT(m.size() == 4);
  CAM_EXPECT(nearlyEqual(m[1].from, Vec3{5, 8, 5}, 1e-12) && nearlyEqual(m[1].to, Vec3{0, 0, 5}, 1e-12));
  CAM_EXPECT(nearlyEqual(m[1].localShift, Vec3{5, 2, 0}, 1e-12) && m[1].offsetChanges == 1);
  // G52 X0 cancels X only: the program X moves back by 5, Y keeps its shift.
  CAM_EXPECT(nearlyEqual(m[2].from, Vec3{5, 0, 5}, 1e-12) && nearlyEqual(m[2].localShift, Vec3{0, 2, 0}, 1e-12));
  CAM_EXPECT(m[3].wcs == "G55" && nearlyEqual(m[3].localShift, Vec3{0, 2, 0}, 1e-12));  // applies to all systems
  const auto& c = r.value().offsetChanges;
  CAM_ASSERT(c.size() == 2);
  CAM_EXPECT(c[0].kind == OffsetChangeKind::kLocalShift && nearlyEqual(c[0].xyz, Vec3{5, 2, 0}, 1e-12));
  expectRefused("G0 X0. Y0. Z1.\nG91 G52 X1.\n", opt, RefusalKind::kCannotVerify, "G52 in G91", 2);
  expectRefused("G52\n", opt, RefusalKind::kControlAlarm, "G52 without X, Y or Z", 1);
}

// G92 (HAAS): the current position reads as the given values; G92 cancels G52 [WB p.44].
CAM_TEST(HaasOffsets, G92Shift) {
  InterpOptions opt = haasTestOptions();
  opt.allowOffsetChanges = true;
  changeSettings(opt, {{"coordinate_system", setting("persistent_through_reset")}});
  auto r = interpret("G90 G0 X10. Y10. Z5.\nG92 X0. Y0.\nG0 X1.\nM30\n", opt);
  CAM_ASSERT(r.ok());
  const auto& m = r.value().motions;
  CAM_ASSERT(m.size() == 2);
  CAM_EXPECT(nearlyEqual(m[1].from, Vec3{0, 0, 5}, 1e-12) && nearlyEqual(m[1].to, Vec3{1, 0, 5}, 1e-12));
  CAM_EXPECT(nearlyEqual(m[1].localShift, Vec3{10, 10, 0}, 1e-12));
  // After G52 X5 the tool at work X10 reads X5; G92 X0 makes the whole shift 10 and clears G52.
  auto s = interpret("G90 G0 X10. Y10. Z5.\nG52 X5. Y0. Z0.\nG92 X0.\nG0 X1.\nM30\n", opt);
  CAM_ASSERT(s.ok());
  CAM_EXPECT(nearlyEqual(s.value().motions.back().localShift, Vec3{10, 0, 0}, 1e-12));
  CAM_EXPECT(nearlyEqual(s.value().motions.back().from, Vec3{0, 10, 5}, 1e-12));
  expectRefused("G90 G0 X10. Y10. Z5.\nG52 X0. Y0. Z1.\nG92 X0.\n", opt, RefusalKind::kCannotVerify, "while G52 shifts Z", 3);
  expectRefused("G92 X0.\n", opt, RefusalKind::kUnknownPosition, "unknown position", 1);
  expectRefused("G0 X0. Y0. Z0.\nG92 X1.\nG55\n", opt, RefusalKind::kCannotVerify, "G92 shift is active", 3);
}

// ---------------------------------------------------------------- refusal kinds

CAM_TEST(HaasErrors, StableRefusalKinds) {
  expectRefused("G90 G17\nG20\n", haasTestOptions(), RefusalKind::kUnitsMismatch, "G20 (inch) on a control set up in mm", 2);
  expectRefused("G90 G18 G0 X10. Y0. Z0.\nG2 X0. Z10. I-10. J5. F100\n", haasTestOptions(), RefusalKind::kArcPlaneWords,
                " is not a centre word for an arc in G1", 2);
  expectRefused("G0 X0. Y0. Z5.\nM98 P9999\n", haasTestOptions(), RefusalKind::kSubprogramNotFound, ": M98: program O9999 was not supplied with the job", 2);
  expectRefused("G0 X0. Y0. Z5.\nM99\n", haasTestOptions(), RefusalKind::kSubprogramFlow, "M99 in the main program", 2);
  expectRefused("G0 X1. X2.\n", haasTestOptions(), RefusalKind::kSyntax, "given twice", 1);
  expectRefused("G0 A1\n", haasTestOptions(), RefusalKind::kUnsupportedWord, "unsupported word 'A'", 1);
  expectRefused("G0 X0. Y0. Z0.\nG1 X5.\n", haasTestOptions(), RefusalKind::kControlAlarm, "without feed rate", 2);
  expectRefused("G0 X0. Y0. Z0.\nG2 X10. Y0. I3. J0. F100\n", haasTestOptions(), RefusalKind::kArcGeometry, "radius mismatch", 2);
  expectRefused("G41 D1 G1 X1. F100\n", haasTestOptions(), RefusalKind::kNeedsMachineSetting, "Setting 40", 1);
  expectRefused("G0 X0. Y-5. Z0.\nG41 D7 G1 X0. Y0. F100\n", compOptions(CompStartup::kTypeA), RefusalKind::kCutterComp, "no value for D7", 2);
  InterpOptions limit = haasTestOptions();
  limit.maxBlocks = 100;
  expectRefused("M97 P5 L999\nM30\nN5 G0 X1.\nM99\n", limit, RefusalKind::kRunawayProgram, "blocks executed");
  // A refusal inside a subprogram carries the kind through the call chain.
  InterpOptions sub = haasTestOptions();
  sub.subprograms[10] = "O10\nG0 X1. Y1. Z1.\nG68 R10.\nM99\n";
  expectRefused("M98 P10\nM30\n", sub, RefusalKind::kUnsupportedCode, "O10 line 3: unsupported G code G68");
  // Success leaves the failure empty.
  InterpFailure f;
  f.kind = RefusalKind::kSyntax;
  CAM_EXPECT(interpret("G0 X1.\nM30\n", haasTestOptions(), &f).ok() && f.kind == RefusalKind::kNone && f.message.empty());
}

// Integer F words are read as written, with a warning naming Setting 77.
CAM_TEST(HaasErrors, IntegerFeedWarns) {
  auto r = interpret("G0 X0. Y0. Z0.\nG1 X5. F100\nG1 X6. F120.\nM30\n", haasTestOptions());
  CAM_ASSERT(r.ok());
  CAM_EXPECT(r.value().motions[1].feed == 100.0);
  bool warned = false;
  for (const auto& w : r.value().warnings) warned = warned || (contains(w, "line 2:") && contains(w, "Setting 77"));
  CAM_EXPECT(warned);
}

// ---------------------------------------------------------------- V6 corpus

CAM_TEST(HaasCorpus, BoltPatterns) {
  const std::string prog = ::cam::testing::readDataFile("fixtures/gcode/haas_corpus/O00105_bolt_patterns.nc");
  CAM_ASSERT(!prog.empty());
  auto r = interpret(prog, haasTestOptions());
  CAM_ASSERT(r.ok());
  CAM_EXPECT(r.value().reachedEnd);
  const auto circle = cycleBottoms(r.value(), -5);
  CAM_ASSERT(circle.size() == 6);
  const double pi = std::acos(-1.0);
  for (int i = 0; i < 6; ++i)
    CAM_EXPECT(nearlyEqual(circle[i], Vec3{50 + 20 * std::cos(i * pi / 3), 40 + 20 * std::sin(i * pi / 3), -5}, 1e-9));
  const auto arc = cycleBottoms(r.value(), -12);
  CAM_ASSERT(arc.size() == 3);
  for (int i = 0; i < 3; ++i) {
    const double a = (15.0 + 30.0 * i) * pi / 180.0;
    CAM_EXPECT(nearlyEqual(arc[i], Vec3{50 + 30 * std::cos(a), 40 + 30 * std::sin(a), -12}, 1e-9));
  }
  for (const auto& m : r.value().motions)
    if (m.fromCycle) CAM_EXPECT(m.patternCode == 70 || m.patternCode == 71);
}

CAM_TEST(HaasCorpus, BoringG76G77) {
  const std::string prog = ::cam::testing::readDataFile("fixtures/gcode/haas_corpus/O00106_boring_g76_g77.nc");
  CAM_ASSERT(!prog.empty());
  InterpOptions opt = haasTestOptions();
  changeSettings(opt, {{"g76_g77_shift", setting("x_minus")}});  // Setting 27 = X- on the shop's control
  auto r = interpret(prog, opt);
  CAM_ASSERT(r.ok());
  // G76 at two holes: bore to -15, shift 0.3 toward X-, out to the initial level 25.
  const auto g76 = cycleBottoms(r.value(), -15);
  CAM_ASSERT(g76.size() == 2);
  CAM_EXPECT(nearlyEqual(g76[0], Vec3{20, 20, -15}, 1e-12) && nearlyEqual(g76[1], Vec3{60, 20, -15}, 1e-12));
  int shiftedOut = 0, dwells = 0;
  for (const auto& m : r.value().motions)
    if (m.cycleCode == 76 && m.kind == MotionKind::kRapid && std::fabs(m.to.z - 25) < 1e-12 &&
        (std::fabs(m.to.x - 19.7) < 1e-12 || std::fabs(m.to.x - 59.7) < 1e-12))
      ++shiftedOut;
  for (const auto& e : r.value().events) dwells += e.kind == EventKind::kDwell;
  CAM_EXPECT(shiftedOut == 2 && dwells == 2);
  // G77: rapid in shifted to R-24, bore up to -18 on centre, the bore move with the spindle on.
  const auto g77 = cycleBottoms(r.value(), -18);
  CAM_ASSERT(g77.size() == 1);
  CAM_EXPECT(nearlyEqual(g77[0], Vec3{20, 20, -18}, 1e-12));
  for (const auto& m : r.value().motions)
    if (m.cycleCode == 77 && m.kind == MotionKind::kLinear) CAM_EXPECT(m.spindleOn && nearlyEqual(m.from, Vec3{20, 20, -24}, 1e-12));
}

CAM_TEST(HaasCorpus, CircularPocketG13) {
  const std::string prog = ::cam::testing::readDataFile("fixtures/gcode/haas_corpus/O00107_circular_pocket_g13.nc");
  CAM_ASSERT(!prog.empty());
  InterpOptions opt = haasTestOptions();
  changeSettings(opt, {{"circular_pocket_path", setting("semicircle_lead_in")}});
  changeSettings(opt, {{"d_offset_measure", setting("diameter")}});
  opt.dOffsets = {{1, 10.0}};
  opt.allowMachineCoordinateMoves = true;
  auto r = interpret(prog, opt);
  CAM_ASSERT(r.ok());
  int arcs = 0;
  double minZ = 0;
  for (const auto& m : r.value().motions) {
    if (m.kind == MotionKind::kArc) {
      ++arcs;
      CAM_EXPECT(m.ccw && m.cycleCode == 13 && m.feed == 400.0);
      CAM_EXPECT(std::fabs(m.to.x - 50) <= 10 + 1e-9);  // tool centre within radius 15 - 5
    }
    if (!std::isnan(m.to.z)) minZ = std::min(minZ, m.to.z);
  }
  CAM_EXPECT(arcs == 12);
  CAM_EXPECT_NEAR(minZ, -6.0, 1e-12);
  CAM_EXPECT(r.value().motions.back().machineCoords && r.value().motions.back().machineTo.z == 0.0);
}

CAM_TEST(HaasCorpus, PeckIJKAndDwells) {
  const std::string prog = ::cam::testing::readDataFile("fixtures/gcode/haas_corpus/O00108_peck_ijk_dwell.nc");
  CAM_ASSERT(!prog.empty());
  InterpOptions opt = haasTestOptions();
  changeSettings(opt, {{"dwell_p_without_decimal", setting("milliseconds")}});  // [WB p.46]
  changeSettings(opt, {{"g83_clearance", setting(0.254)}});
  auto r = interpret(prog, opt);
  CAM_ASSERT(r.ok());
  std::vector<double> secs;
  for (const auto& e : r.value().events)
    if (e.kind == EventKind::kDwell) secs.push_back(e.dwellSeconds);
  CAM_ASSERT(secs.size() == 3);
  CAM_EXPECT_NEAR(secs[0], 0.5, 1e-12);
  CAM_EXPECT_NEAR(secs[1], 0.5, 1e-12);
  CAM_EXPECT_NEAR(secs[2], 1.5, 1e-12);
  // Five pecks per hole (4, 3, 2, 1.5, 1.5 from R2 to -10), two holes.
  int pecks = 0;
  for (const auto& m : r.value().motions) pecks += m.cycleCode == 83 && m.kind == MotionKind::kLinear;
  CAM_EXPECT(pecks == 10);
}

// ---------------------------------------------------------------- state for V4 / V8 consumers

// Every motion carries the X/Y/Z words of its own block (V4 no longer needs to read the line).
CAM_TEST(HaasState, AxisWordFlags) {
  InterpOptions opt = haasTestOptions();
  opt.allowMachineCoordinateMoves = true;
  auto r = interpret("G90 G0 X1. Y2. Z30.\nY5.\nG98 G81 X4. Z-1. R1. F100\nX6.\nG80 G0\nG53 G49 Z0.\nG28 G91 Y0.\nM30\n", opt);
  CAM_ASSERT(r.ok());
  const auto& m = r.value().motions;
  auto flags = [](const Motion& x) { return (x.xWord ? 1 : 0) | (x.yWord ? 2 : 0) | (x.zWord ? 4 : 0); };
  CAM_ASSERT(m.size() == 13);
  CAM_EXPECT(flags(m[0]) == 7);
  CAM_EXPECT(flags(m[1]) == 2);
  for (int i = 2; i <= 5; ++i) CAM_EXPECT(flags(m[i]) == 5 && m[i].line == 3);  // G81 X4 Z-1: every cycle move
  for (int i = 6; i <= 9; ++i) CAM_EXPECT(flags(m[i]) == 1 && m[i].line == 4);  // X6: next hole
  CAM_EXPECT(m[10].machineCoords && flags(m[10]) == 4);
  CAM_EXPECT(m[11].line == 7 && flags(m[11]) == 2 && flags(m[12]) == 2);  // G28: via point and home
}

// Compensated motions keep the flags of the block that programmed them (look-ahead delays them).
CAM_TEST(HaasState, AxisWordFlagsThroughCutterComp) {
  auto r = interpret("G90 G17 G0 X-10. Y-10. Z-1.\nG41 D1 G1 X0. Y0. F100\nY10.\nX10.\nG40 X20. Y20.\nM30\n",
                     compOptions(CompStartup::kTypeA));
  CAM_ASSERT(r.ok());
  for (const auto& m : r.value().motions) {
    if (m.line == 3) CAM_EXPECT(!m.xWord && m.yWord && !m.zWord);
    if (m.line == 4) CAM_EXPECT(m.xWord && !m.yWord && !m.zWord);
  }
}

// G43/G49 in a block without motion: an event with the state after it.
CAM_TEST(HaasState, ToolLengthEventWithoutMotion) {
  auto r = interpret("G90 G0 X0. Y0. Z50.\nG43 H3\nG0 Z5.\nG49\nG43 H4 Z20.\nG49 X1.\nM30\n", haasTestOptions());
  CAM_ASSERT(r.ok());
  std::vector<InterpEvent> tl;
  for (const auto& e : r.value().events)
    if (e.kind == EventKind::kToolLengthOffset) tl.push_back(e);
  CAM_ASSERT(tl.size() == 2);  // lines 5 and 6 move: their state is on their motions
  CAM_EXPECT(tl[0].line == 2 && tl[0].motionIndex == 1 && tl[0].lengthComp && tl[0].hRegister == 3);
  CAM_EXPECT(tl[1].line == 4 && tl[1].motionIndex == 2 && !tl[1].lengthComp && tl[1].hRegister == -1);
  const auto& m = r.value().motions;
  CAM_ASSERT(m.size() == 4);
  CAM_EXPECT(m[1].lengthComp && m[1].hRegister == 3);
  CAM_EXPECT(m[2].lengthComp && m[2].hRegister == 4 && m[2].zWord);
  CAM_EXPECT(!m[3].lengthComp && m[3].hRegister == -1 && !m[3].zWord);
}

// Spindle reversals while running: M03 <-> M04 and the tapping cycle (bottom and back at R).
CAM_TEST(HaasState, SpindleReverseEvents) {
  auto r = interpret("G90 G0 X0. Y0. Z10. S500 M03\nM04\nM03\nM05\nM04\nG0 Z11.\nM30\n", haasTestOptions());
  CAM_ASSERT(r.ok());
  std::vector<InterpEvent> rev;
  for (const auto& e : r.value().events)
    if (e.kind == EventKind::kSpindleReverse) rev.push_back(e);
  CAM_ASSERT(rev.size() == 2);  // M04 after M05 starts the spindle, it does not reverse it
  CAM_EXPECT(rev[0].line == 2 && rev[0].spindleDirection == -1 && rev[0].cycleCode == 0 && rev[0].motionIndex == 1);
  CAM_EXPECT(rev[1].line == 3 && rev[1].spindleDirection == 1);

  // G84 with the spindle running forward: reverse at the bottom, forward again at R. Motions:
  // 0 setup, 1 over the hole, 2 to R, 3 feed in, 4 feed out (reversed), 5 retract (G98).
  auto tap = interpret("G90 G0 X0. Y0. Z10. S500 M03\nG98 G84 X5. Y5. Z-6. R2. F625\nG80\nM30\n", haasTestOptions());
  CAM_ASSERT(tap.ok());
  rev.clear();
  for (const auto& e : tap.value().events)
    if (e.kind == EventKind::kSpindleReverse) rev.push_back(e);
  CAM_ASSERT(rev.size() == 2);
  CAM_EXPECT(rev[0].cycleCode == 84 && rev[0].spindleDirection == -1 && rev[0].motionIndex == 4 && rev[0].line == 2);
  CAM_EXPECT(rev[1].cycleCode == 84 && rev[1].spindleDirection == 1 && rev[1].motionIndex == 5);
  CAM_EXPECT(tap.value().motions[4].spindleDirection == -1 && tap.value().motions[5].spindleDirection == 1);

  // G74 while the spindle runs M03: the cycle reverses it to M04 first.
  auto left = interpret("G90 G0 X0. Y0. Z10. S300 M03\nG99 G74 X5. Y5. Z-6. R2. F300\nG80\nM30\n", haasTestOptions());
  CAM_ASSERT(left.ok());
  rev.clear();
  for (const auto& e : left.value().events)
    if (e.kind == EventKind::kSpindleReverse) rev.push_back(e);
  CAM_ASSERT(rev.size() == 3);
  CAM_EXPECT(rev[0].spindleDirection == -1 && rev[0].motionIndex == 2 && rev[0].cycleCode == 74);
  CAM_EXPECT(rev[1].spindleDirection == 1 && rev[2].spindleDirection == -1);
}

// Hole-bottom dwells say which cycle they belong to; G04 does not.
CAM_TEST(HaasState, HoleBottomDwellCarriesCycle) {
  auto r = interpret("G90 G0 X0. Y0. Z10.\nG98 G82 X5. Y5. Z-4. R2. P0.3 F100\nG80\nG04 P1.\nM30\n", haasTestOptions());
  CAM_ASSERT(r.ok());
  const auto& ev = r.value().events;
  CAM_ASSERT(ev.size() == 2);
  CAM_EXPECT(ev[0].kind == EventKind::kDwell && ev[0].cycleCode == 82 && ev[0].dwellP == 0.3 && ev[0].motionIndex == 4);
  CAM_EXPECT(ev[1].kind == EventKind::kDwell && ev[1].cycleCode == 0 && ev[1].dwellP == 1.0);
}

// The interference alarm (including an inside arc smaller than the comp radius, a gouge) has its
// own refusal kind; other comp refusals keep kCutterComp.
CAM_TEST(HaasState, CutterCompInterferenceKind) {
  const char* square =
      "G90 G17 G21 G0 X5. Y5. Z-1.\nG42 D1 G1 X0. Y0. F100\nY10.\nX10.\nY0.\nX0.\nG40 X5. Y5.\nM30\n";
  expectRefused(square, compOptions(CompStartup::kTypeA, 12.0), RefusalKind::kCutterCompInterference,
                "cutter compensation interference", 4);
  expectRefused("G90 G17 G0 X0. Y0. Z1.\nG41 D1 G2 X5. Y5. R5. F100\n", compOptions(CompStartup::kTypeA),
                RefusalKind::kCutterComp, "G41/G42 must be on a G0/G1 block", 2);
  expectRefused("G90 G17 G0 X-10. Y0. Z-1.\nG41 D1 G1 X0. Y0. F100\nG3 X0. Y4. R2.\nG40 G1 X-10. Y4.\nM30\n",
                compOptions(CompStartup::kTypeA, 10.0), RefusalKind::kCutterCompInterference,
                "not larger than the cutter compensation radius", 3);
  CAM_EXPECT(std::string(refusalKindName(RefusalKind::kCutterCompInterference)) == "cutter_comp_interference");
  CAM_EXPECT(std::string(refusalKindName(RefusalKind::kToolLengthNoH)) == "tool_length_no_h");
}

// ---------------------------------------------------------------- Fusion 360 Haas post forms
// Block forms the shop's post ("SBHX HAAS (pre-NGC)", docs/hsim/fusion-sbhx-post.md) writes.
// Hand-written blocks in that style, not post output.

// "G90 G53 G0 Z0." with G43 still active (the post's retract between tools and at the end).
CAM_TEST(FusionPost, G53RetractWithLengthCompActive) {
  InterpOptions opt = haasTestOptions();
  opt.allowMachineCoordinateMoves = true;
  const std::string prog =
      "G90 G54 G0 X1. Y2.\nG0 G43 Z0.6 H2\nG1 Z-0.1 F20.\nG90 G53 G0 Z0.\nG0 X2.\nG90 G53 G0 Y0.\nM30\n";
  // Not known whether G53 ignores the offset: refused on the G53 line.
  expectRefused(prog, opt, RefusalKind::kNeedsMachineSetting, "g53_ignores_length_offset", 4);
  changeSettings(opt, {{"g53_ignores_length_offset", setting(true)}});
  auto r = interpret(prog, opt);
  CAM_ASSERT(r.ok());
  const auto& m = r.value().motions;
  CAM_ASSERT(m.size() == 6);
  // The G53 block carries G0 itself: a machine-coordinate rapid to Z0 (no offset), G43 still modal.
  CAM_EXPECT(m[3].machineCoords && m[3].kind == MotionKind::kRapid && m[3].machineTo.z == 0.0);
  CAM_EXPECT(m[3].lengthComp && m[3].hRegister == 2 && isNaN(m[3].to.z));
  // X and Y moves after it are fine; Z stays unknown in program coordinates.
  CAM_EXPECT(m[4].kind == MotionKind::kRapid && m[4].to.x == 2.0 * 25.4 / 25.4 && isNaN(m[4].to.z));
  CAM_EXPECT(m[5].machineCoords && m[5].machineTo.y == 0.0);
  // G0 is modal after the G53 block: a later X word is a rapid.
  auto modal = interpret("G90 G54 G1 X1. Y2. Z1. F100.\nG90 G53 G0 Z0.\nX3.\nM30\n", opt);
  CAM_ASSERT(modal.ok());
  CAM_EXPECT(modal.value().motions.back().kind == MotionKind::kRapid);
  // A program Z move before G43 H / G49 is refused: whether H applies again is not documented.
  expectRefused("G90 G54 G0 X1. Y2.\nG0 G43 Z0.6 H2\nG90 G53 G0 Z0.\nG0 Z1.\nM30\n", opt, RefusalKind::kCannotVerify,
                "whether the tool length offset applies again", 4);
  expectRefused("G90 G54 G0 X1. Y2.\nG0 G43 Z0.6 H2\nG90 G53 G0 Z0.\nG98 G81 X1. Y1. Z-1. R0.1 F10.\nM30\n", opt,
                RefusalKind::kCannotVerify, "whether the tool length offset applies again", 4);
  expectRefused("G90 G54 G0 X1. Y2.\nG0 G43 Z0.6 H2\nG90 G53 G0 Z0.\nG28 G91 Z0.\nM30\n", opt, RefusalKind::kCannotVerify,
                "whether the tool length offset applies again", 4);
  // The next tool's "G0 G43 Z.. H.." sets the state again.
  auto next = interpret("G90 G54 G0 X1. Y2.\nG0 G43 Z0.6 H2\nG90 G53 G0 Z0.\nT3 M6\nG0 X1.\nG0 G43 Z0.6 H3\nZ0.1\nM30\n",
                        opt);
  CAM_ASSERT(next.ok());
  CAM_EXPECT(next.value().motions.back().hRegister == 3);
  // G53 G49 Z keeps working without the option.
  changeSettings(opt, {{"g53_ignores_length_offset", setting(false)}});
  CAM_EXPECT(interpret("G90 G54 G0 X1. Y2.\nG0 G43 Z0.6 H2\nG53 G49 Z0.\nG0 Z1.\nM30\n", opt).ok());
}

// "T3" alone after the G43 block preloads the next tool: no tool change, the spindle tool stays.
CAM_TEST(FusionPost, LoneTWordPreselectsOnly) {
  auto r = interpret("T2 M6\nS5000 M3\nG90 G54 G0 X1. Y1.\nG0 G43 Z1. H2\nT3\nG1 Z0.1 F20.\nT2 M6\nM30\n", haasTestOptions());
  CAM_ASSERT(r.ok());
  int changes = 0;
  for (const auto& e : r.value().events) changes += e.kind == EventKind::kToolChange ? 1 : 0;
  CAM_EXPECT(changes == 2);  // only the two M06 blocks
  const auto& m = r.value().motions;
  CAM_ASSERT(m.size() == 3);
  CAM_EXPECT(m[1].tool == 2 && m[1].requestedTool == 2);
  CAM_EXPECT(m[2].tool == 2 && m[2].requestedTool == 3 && m[2].spindleOn);
}

// DPRNT[text] (the shop's post wraps each in G103 P1 / G103 P0): serial output, no motion.
CAM_TEST(FusionPost, PlainDprntIsANote) {
  const std::string prog =
      "%\nG103 P1\nDPRNT[JOB - 1001 PLATE - START]\nG103 P0\nN10 G90 G0 X1. Y1. Z1.\nN15 DPRNT[OP - FACE T2]\n"
      "/ DPRNT[TOOLS - CHECK]\nX2.\nM30\n%\n";
  auto r = interpret(prog, haasTestOptions());
  CAM_ASSERT(r.ok());
  CAM_EXPECT(r.value().motions.size() == 2);
  std::vector<std::string> notes;
  for (const auto& e : r.value().events)
    if (e.kind == EventKind::kNote && contains(e.text, "DPRNT")) notes.push_back(e.text);
  CAM_ASSERT(notes.size() == 2);  // the block-deleted one is skipped
  CAM_EXPECT(contains(notes[0], "JOB - 1001 PLATE - START") && contains(notes[1], "OP - FACE T2"));
  InterpOptions off = haasTestOptions();
  changeSettings(off, {{"block_delete", setting(false)}});
  auto r2 = interpret(prog, off);
  CAM_ASSERT(r2.ok());
  int n = 0;
  for (const auto& e : r2.value().events) n += e.kind == EventKind::kNote && contains(e.text, "DPRNT") ? 1 : 0;
  CAM_EXPECT(n == 3);
  // Macro variables in DPRNT, or DPRNT with other words, are refused.
  expectRefused("G0 X1. Y1. Z1.\nDPRNT[SN #599[44]]\nM30\n", haasTestOptions(), RefusalKind::kCannotVerify, "DPRNT with macro", 2);
  expectRefused("G0 X1. Y1. Z1.\nG0 X2. DPRNT[A]\nM30\n", haasTestOptions(), RefusalKind::kCannotVerify, "DPRNT in a block with", 2);
  expectRefused("G0 X1. Y1. Z1.\nDPRNT[A] X1.\nM30\n", haasTestOptions(), RefusalKind::kCannotVerify, "DPRNT with macro", 2);
  auto d = findDprnt("DPRNT[ABC 1.5]");
  CAM_ASSERT(d.has_value());
  CAM_EXPECT(d->plainText && d->start == 0 && d->text == "ABC 1.5");
  CAM_EXPECT(!findDprnt("G0 X1.").has_value());
}

// Codes the post writes only with options or operations hsim does not model: refused with the
// reason on the line.
CAM_TEST(FusionPost, UnmodelledCodesSayWhy) {
  expectRefused("G0 X1. Y1. Z1.\nG65 P9832\nM30\n", haasTestOptions(), RefusalKind::kUnsupportedCode, "G65 macro call", 2);
  expectRefused("G0 X1. Y1. Z1.\nG65 P9810 Z-0.2 F50.\nM30\n", haasTestOptions(), RefusalKind::kUnsupportedCode, "G65 macro call", 2);
  expectRefused("G0 X1. Y1. Z1.\nG47 E10. F10. I0. J0.25 P1 X1. Y1. Z-0.01 R0.1 (0001)\nM30\n", haasTestOptions(),
                RefusalKind::kUnsupportedCode, "G47 engraving", 2);
  expectRefused("G0 X1. Y1. Z1.\n#3006=1(CHECK PART)\nM30\n", haasTestOptions(), RefusalKind::kUnsupportedWord, "#3006 stop message", 2);
  expectRefused("G0 X1. Y1. Z1.\nG1 X2. F#101\nM30\n", haasTestOptions(), RefusalKind::kUnsupportedWord, "parametric feeds", 2);
  expectRefused("G0 X1. Y1. Z1.\nG95\nM30\n", haasTestOptions(), RefusalKind::kUnsupportedCode, "G95", 2);
  expectRefused("G0 X1. Y1. Z1.\nM31\nM30\n", haasTestOptions(), RefusalKind::kUnsupportedCode, "M31", 2);
  // G187 without P (the post's "back to the machine default" form).
  expectRefused("G0 X1. Y1. Z1.\nG187\nM30\n", haasTestOptions(), RefusalKind::kCannotVerify, "G187", 2);
}

// The post's dwell "G94 G4 P<ms>" and the integer-millisecond cycle dwell.
CAM_TEST(FusionPost, DwellInMilliseconds) {
  InterpOptions opt = haasTestOptions();
  changeSettings(opt, {{"dwell_p_without_decimal", setting("milliseconds")}});
  auto r = interpret("G90 G0 X0. Y0. Z1. S500 M3\nG94 G4 P1500\nG98 G82 X1. Y1. Z-0.2 R0.1 P250 F5.\nG80\nM30\n", opt);
  CAM_ASSERT(r.ok());
  std::vector<double> secs;
  for (const auto& e : r.value().events)
    if (e.kind == EventKind::kDwell) secs.push_back(e.dwellSeconds);
  CAM_ASSERT(secs.size() == 2);
  CAM_EXPECT_NEAR(secs[0], 1.5, 1e-12);
  CAM_EXPECT_NEAR(secs[1], 0.25, 1e-12);
}

// ------------------------------------------------------------------ review findings
namespace {
InterpOptions reviewInchControl() {
  InterpOptions o = haasTestOptions();
  changeSettings(o, {{"power_up_units", setting("inch")}});
  return o;
}
// The refusal kind of a program (kNone when it is accepted).
RefusalKind interpretRefusal(const std::string& program, const InterpOptions& o = haasTestOptions()) {
  InterpFailure f;
  auto r = interpret(program, o, &f);
  return r.ok() ? RefusalKind::kNone : f.kind;
}
}  // namespace

// Review finding 4: blocks without XY motion inside G41/G42 (M08, G04, M09) count against the
// look-ahead limit exactly like Z-only moves do (two or more of them change the corner vector on a
// Fanuc-style control).
CAM_TEST(Review, NonMotionBlocksInCompAreLimited) {
  InterpOptions o = haasTestOptions();
  changeSettings(o, {{"d_offset_measure", setting("diameter")}});
  changeSettings(o, {{"comp_startup", setting("type_a")}, {"comp_style", setting("fanuc")}});
  o.dOffsets = {{1, 10.0}};
  changeSettings(o, {{"comp_max_non_plane_blocks", setting(static_cast<int>(1))}});
  const std::string head = "G90 G0 X-20. Y0. Z5.\nG1 Z-1. F100.\nG41 D1 G1 X0. Y0.\nG1 X50.\n";
  const std::string tail = "G1 Y50.\nG40 G1 X70. Y60.\nM30\n";
  auto r = interpret(head + "M8\nG4 P100\nM9\n" + tail, o);
  CAM_ASSERT(!r.ok());
  CAM_EXPECT(contains(r.error().message, "line 6:"));
  CAM_EXPECT(contains(r.error().message, "without XY motion in cutter compensation"));
  CAM_EXPECT(interpretRefusal(head + "M8\nG4 P100\nM9\n" + tail, o) == RefusalKind::kCutterComp);
  // Mixed: one Z-only move and one M code are two blocks.
  CAM_EXPECT(!interpret(head + "Z-1.1\nM8\n" + tail, o).ok());
  // Same limit as two Z-only blocks.
  CAM_EXPECT(!interpret(head + "Z-1.1\nZ-1.2\n" + tail, o).ok());
  // One block without XY motion is within the limit; comment-only lines do not count.
  CAM_EXPECT(interpret(head + "M8\n(COMMENT)\n" + tail, o).ok());
  CAM_EXPECT(interpret(head + "Z-1.1\n" + tail, o).ok());
}

// Review finding 2: a canned cycle started with the tool below R. The interpreter used to emit
// one diagonal rapid from (x0, y0, z0) to (hole, R); the control either moves XY at z0 first and
// then Z up to R, or raises Z first, and which one is not documented. Refused (cannot verify).
CAM_TEST(Review, CycleFromBelowRIsNotADiagonal) {
  const std::string p = "G90 G0 X0. Y0. Z-5.\nG98 G81 X50. Y0. Z-10. R2. F100.\nG80\nM30\n";
  auto r = interpret(p, haasTestOptions());
  CAM_ASSERT(!r.ok());
  CAM_EXPECT(contains(r.error().message, "line 2:"));
  CAM_EXPECT(contains(r.error().message, "below the R plane"));
  CAM_EXPECT(interpretRefusal(p) == RefusalKind::kCannotVerify);
  // Starting at R or above is unchanged: no diagonal rapid.
  auto ok = interpret("G90 G0 X0. Y0. Z2.\nG98 G81 X50. Y0. Z-10. R2. F100.\nG80\nM30\n", haasTestOptions());
  CAM_ASSERT(ok.ok());
  for (const auto& m : ok.value().motions)
    if (m.fromCycle) CAM_EXPECT(m.from.z == m.to.z || (m.from.x == m.to.x && m.from.y == m.to.y));
}

// Review finding 3: two codes of one modal group in a block used to be "last one wins".
CAM_TEST(Review, TwoMotionCodesInOneBlockAreRefused) {
  const std::string p = "G90 G0 X0. Y0. Z5.\nG1 G0 X10. F100.\nM30\n";
  auto r = interpret(p, haasTestOptions());
  CAM_ASSERT(!r.ok());
  CAM_EXPECT(contains(r.error().message, "line 2: G1 and G0 are in the same modal group"));
  CAM_EXPECT(interpretRefusal(p) == RefusalKind::kCannotVerify);
  CAM_EXPECT(!interpret("G90 G0 X0. Y0. Z5.\nG1 G2 X10. R5. F100.\nM30\n", haasTestOptions()).ok());
  CAM_EXPECT(!interpret("G90 G0 X0. Y0. Z5.\nG0 G81 X10. Z-1. R1. F100.\nG80\nM30\n", haasTestOptions()).ok());
  // G0 then G80 in one block: refused (G80 last would leave no motion mode for the axis words).
  CAM_EXPECT(!interpret("G90 G0 X0. Y0. Z5.\nG0 G80 Z10.\nM30\n", haasTestOptions()).ok());
}
CAM_TEST(Review, G90G91InOneBlockAreRefused) {
  auto r = interpret("G90 G0 X0. Y0. Z5.\nG91 G90 X10.\nM30\n", haasTestOptions());
  CAM_ASSERT(!r.ok());
  CAM_EXPECT(contains(r.error().message, "line 2: G91 and G90 are in the same modal group"));
}
CAM_TEST(Review, TwoWorkOffsetsInOneBlockAreRefused) {
  CAM_EXPECT(interpretRefusal("G90 G54 G55 G0 X0. Y0. Z5.\nM30\n") == RefusalKind::kCannotVerify);
  InterpOptions o = haasTestOptions();
  changeSettings(o, {{"g154_selects_work_offset", setting(true)}});
  CAM_EXPECT(!interpret("G90 G54 G110 G0 X0. Y0. Z5.\nM30\n", o).ok());
  CAM_EXPECT(!interpret("G90 G55 G154 P1 G0 X0. Y0. Z5.\nM30\n", o).ok());
}
CAM_TEST(Review, OtherSameGroupPairsAreRefused) {
  for (const char* p : {"G17 G18 G0 X0. Y0. Z5.\nM30\n", "G98 G99 G0 X0. Y0. Z5.\nM30\n",
                        "G21 G20 G0 X0. Y0. Z5.\nM30\n", "G0 X-20. Y0. Z5.\nG41 G42 D1 G1 X0. Y0. F100.\nM30\n"}) {
    InterpOptions o = haasTestOptions();
    o.allowInchPrograms = true;
    CAM_EXPECT(interpretRefusal(p, o) == RefusalKind::kCannotVerify);
  }
}
// Codes of different groups (and the non-modal G28 / G53) still combine as posts write them;
// "G80 G00" is the one same-group pair allowed (cancel, then rapid).
CAM_TEST(Review, DifferentGroupsInOneBlockStillWork) {
  InterpOptions o = haasTestOptions();
  o.homeWorkOffsets = {{"G54", {-300, -200, -400}}};
  o.homeG52AtStart = Vec3{0, 0, 0};
  o.allowMachineCoordinateMoves = true;
  auto r = interpret("G90 G17 G40 G49 G80 G21\nG00 G90 G54 X1. Y2.\nZ5.\nG98 G81 X4. Z-1. R1. F100.\n"
                     "G80 G00 Z20.\nG90 G53 G0 Z0.\nG91 G28 Z0.\nG90\nM30\n", o);
  if (!r.ok()) std::printf("%s\n", r.error().message.c_str());
  CAM_ASSERT(r.ok());
  // Same code twice is not ambiguous.
  CAM_EXPECT(interpret("G90 G90 G0 X0. Y0. Z5.\nM30\n", haasTestOptions()).ok());
}

// Review finding 1: a Haas reads an axis / arc / length word without a decimal point in the least
// input increment (X1 = 0.0001 in on an inch control), not as 1 inch. Refused (cannot verify).
CAM_TEST(Review, AxisWordWithoutDecimalPointIsRefused) {
  const std::string p = "G20 G90 G0 X1 Y2 Z1.\nM30\n";
  auto r = interpret(p, reviewInchControl());
  CAM_ASSERT(!r.ok());
  CAM_EXPECT(contains(r.error().message, "line 1: X1: number without a decimal point"));
  CAM_EXPECT(contains(r.error().message, "0.0001 in"));
  InterpFailure f;
  CAM_EXPECT(!interpret(p, reviewInchControl(), &f).ok());
  CAM_EXPECT(f.kind == RefusalKind::kCannotVerify);
  // Every length word, on a metric control too.
  for (const char* q : {"G0 X0. Y0. Z-5\nM30\n", "G0 X0. Y0. Z5.\nG98 G81 X1. Y1. Z-1. R2 F100.\nG80\nM30\n",
                        "G0 X0. Y0. Z5.\nG98 G83 X1. Y1. Z-5. R2. Q1 F100.\nG80\nM30\n"})
    CAM_EXPECT(interpretRefusal(q) == RefusalKind::kCannotVerify);
  // Zero is zero in any increment; integer words that are not lengths stay accepted.
  auto ok = interpret("G20 G90 G0 X0 Y0 Z1.\nT1 M6\nS1000 M3\nG43 H1 Z1.\nG4 P500\nN10 G1 X1. F10.\nM30\n",
                      reviewInchControl());
  if (!ok.ok()) std::printf("%s\n", ok.error().message.c_str());
  CAM_EXPECT(ok.ok());
  CAM_EXPECT(interpret("G90 G0 X-1.5 Y.5 Z+2.\nX10. Y-.25\nM30\n", haasTestOptions()).ok());
}

CAM_TEST(Review, ArcCentreWithoutDecimalPointIsRefused) {
  const std::string head = "G20 G90 G0 X0. Y0. Z1.\nG1 F10. X1.\n";
  CAM_EXPECT(interpretRefusal(head + "G2 X0. Y-1. I-1 J0\nM30\n", reviewInchControl()) == RefusalKind::kCannotVerify);
  CAM_EXPECT(interpretRefusal(head + "G2 X0. Y-1. R1\nM30\n", reviewInchControl()) == RefusalKind::kCannotVerify);
  CAM_EXPECT(interpret(head + "G2 X0. Y-1. I-1. J0\nM30\n", reviewInchControl()).ok());
}
