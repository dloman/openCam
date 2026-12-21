// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
#include <cmath>
#include <string>
#include <utility>
#include <vector>

#include "engine/fixtures/fixtures.h"
#include "engine/testing/cam_test.h"
#include "engine/types/frame.h"
#include "engine/types/machine.h"
#include "engine/types/mesh.h"
#include "engine/types/params.h"
#include "engine/types/region2d.h"
#include "engine/types/result.h"

using namespace cam;

CAM_TEST(Vec, CrossAndNorm) {
  CAM_EXPECT_NEAR(cross(Vec2{1, 0}, Vec2{0, 1}), 1.0, 1e-15);
  CAM_EXPECT(nearlyEqual(cross(Vec3{1, 0, 0}, Vec3{0, 1, 0}), Vec3{0, 0, 1}));
  CAM_EXPECT_NEAR(norm(Vec3{3, 4, 12}), 13.0, 1e-12);
  CAM_EXPECT(normalized(Vec2{}) == Vec2{});
}

CAM_TEST(Frame, RoundTrip) {
  Frame f;
  f.origin = {10, 20, 30};
  f.x = {0, 1, 0};
  f.y = {-1, 0, 0};
  f.z = {0, 0, 1};
  CAM_EXPECT(f.isValid());
  const Vec3 p{1, 2, 3};
  CAM_EXPECT(nearlyEqual(f.toLocal(f.toParent(p)), p, 1e-12));
  CAM_EXPECT(nearlyEqual(f.toParent({1, 0, 0}), Vec3{10, 21, 30}, 1e-12));
}

CAM_TEST(Arc, SweepDirections) {
  const ArcSeg2 quarterCcw{{1, 0}, {0, 1}, {0, 0}, true};
  CAM_EXPECT_NEAR(sweep(quarterCcw), kPi / 2, 1e-12);
  const ArcSeg2 threeQuarterCw{{1, 0}, {0, 1}, {0, 0}, false};
  CAM_EXPECT_NEAR(sweep(threeQuarterCw), -3 * kPi / 2, 1e-12);
  const ArcSeg2 full{{1, 0}, {1, 0}, {0, 0}, true};
  CAM_EXPECT_NEAR(sweep(full), kTwoPi, 1e-12);
  CAM_EXPECT_NEAR(length(CurveSeg2{quarterCcw}), kPi / 2, 1e-12);
}

CAM_TEST(Arc, PointAtAndBounds) {
  const CurveSeg2 half = ArcSeg2{{1, 0}, {-1, 0}, {0, 0}, true};
  CAM_EXPECT(nearlyEqual(pointAt(half, 0.5), Vec2{0, 1}, 1e-12));
  const Box2 b = bounds(half);
  CAM_EXPECT_NEAR(b.max.y, 1.0, 1e-12);
  CAM_EXPECT_NEAR(b.min.y, 0.0, 1e-12);
  const CurveSeg2 halfCw = ArcSeg2{{1, 0}, {-1, 0}, {0, 0}, false};
  CAM_EXPECT_NEAR(bounds(halfCw).min.y, -1.0, 1e-12);
}

CAM_TEST(Region, AreasExactForArcs) {
  CAM_EXPECT_NEAR(signedArea(makeRectangle({0, 0}, {4, 3})), 12.0, 1e-12);
  CAM_EXPECT_NEAR(signedArea(makeCircle({5, 5}, 2.0)), kPi * 4.0, 1e-12);
  const double r = 1.0;
  CAM_EXPECT_NEAR(signedArea(makeRoundedRectangle({0, 0}, {10, 6}, r)),
                  60.0 - (4.0 - kPi) * r * r, 1e-12);
  CAM_EXPECT_NEAR(signedArea(reversed(makeCircle({0, 0}, 1.0))), -kPi, 1e-12);
}

CAM_TEST(Region, ClosureAndHoles) {
  Region2D r;
  r.loops.push_back(makeRectangle({0, 0}, {10, 10}));
  r.loops.push_back(reversed(makeCircle({5, 5}, 2.0)));
  for (const auto& l : r.loops) CAM_EXPECT(isClosed(l));
  CAM_EXPECT_NEAR(area(r), 100.0 - kPi * 4.0, 1e-12);
  CAM_EXPECT(isClosed(makeRoundedRectangle({0, 0}, {4, 2}, 1.0)));  // degenerate side lines dropped
}

CAM_TEST(Mesh, CubeVolume) {
  Mesh m;
  m.vertices = {{0, 0, 0}, {1, 0, 0}, {1, 1, 0}, {0, 1, 0}, {0, 0, 1}, {1, 0, 1}, {1, 1, 1}, {0, 1, 1}};
  m.indices = {0, 2, 1, 0, 3, 2, 4, 5, 6, 4, 6, 7, 0, 1, 5, 0, 5, 4,
               1, 2, 6, 1, 6, 5, 2, 3, 7, 2, 7, 6, 3, 0, 4, 3, 4, 7};
  CAM_EXPECT(isStructurallyValid(m));
  CAM_EXPECT_NEAR(signedVolume(m), 1.0, 1e-12);
  CAM_EXPECT_NEAR(surfaceArea(m), 6.0, 1e-12);
}

CAM_TEST(Result, ValueAndError) {
  Result<int> a = 3;
  CAM_EXPECT(a.ok() && a.value() == 3);
  Result<int> b = makeError(ErrorCode::kUnsupported, "nope");
  CAM_EXPECT(!b.ok() && b.error().code == ErrorCode::kUnsupported);
  Status s = Status::Ok();
  CAM_EXPECT(s.ok());
}

CAM_TEST(Params, TypedAccess) {
  ParamSet p;
  p.set("stepover", 1.5);
  p.set("passes", 3LL);
  p.set("climb", true);
  CAM_EXPECT(p.getDouble("stepover").value() == 1.5);
  CAM_EXPECT(p.getDouble("passes").value() == 3.0);
  CAM_EXPECT(p.getBool("climb").value());
  CAM_EXPECT(!p.getString("climb").has_value());
}

// --- MachineDefinition::validate (RFC 0007) ------------------------------------------------

namespace {

// Expects validate() to fail with kInvalidArgument and a message containing `part`.
void expectInvalid(const MachineDefinition& m, const std::string& part, int line) {
  const Status s = validate(m);
  if (s.ok()) {
    testing::reportFailure(__FILE__, line, "expected validate() to fail with '" + part + "'");
    return;
  }
  if (s.error().code != ErrorCode::kInvalidArgument || s.error().message.find(part) == std::string::npos)
    testing::reportFailure(__FILE__, line, "expected '" + part + "', got: " + s.error().message);
  if (hasKinematics(m)) testing::reportFailure(__FILE__, line, "hasKinematics() true for an invalid tree");
}
#define EXPECT_INVALID(m, part) expectInvalid((m), (part), __LINE__)

Link* link(MachineDefinition& m, const std::string& name) {
  for (Link& l : m.links)
    if (l.name == name) return &l;
  return nullptr;
}

}  // namespace

CAM_TEST(MachineValidate, FixturesPass) {
  const MachineDefinition vmc = fixtures::genericHaasVmc();
  CAM_EXPECT(validate(vmc).ok());
  CAM_EXPECT(hasKinematics(vmc));
  CAM_EXPECT(vmc.kinematicType == KinematicType::kThreeAxis);
  const MachineDefinition trunnion = fixtures::genericTrunnionAC();
  CAM_EXPECT(validate(trunnion).ok());
  CAM_EXPECT(hasKinematics(trunnion));
  CAM_EXPECT(trunnion.kinematicType == KinematicType::kTableTable);
}

CAM_TEST(MachineValidate, EmptyLinksPassButHaveNoKinematics) {
  MachineDefinition m = fixtures::genericHaasVmc();
  m.links.clear();
  m.bodies.clear();
  CAM_EXPECT(validate(m).ok());
  CAM_EXPECT(!hasKinematics(m));
  CAM_EXPECT(validate(MachineDefinition{}).ok());
}

CAM_TEST(MachineValidate, UnspecifiedTypeSkipsTheTypeCheck) {
  MachineDefinition m = fixtures::genericTrunnionAC();
  m.kinematicType = KinematicType::kHeadHead;  // wrong for a trunnion
  EXPECT_INVALID(m, "head-head");
  m.kinematicType = KinematicType::kUnspecified;
  CAM_EXPECT(validate(m).ok());
}

CAM_TEST(MachineValidate, Roots) {
  MachineDefinition twoRoots = fixtures::genericHaasVmc();
  link(twoRoots, "head")->parent = "";
  EXPECT_INVALID(twoRoots, "exactly one root");

  MachineDefinition noRoot = fixtures::genericHaasVmc();
  link(noRoot, "base")->parent = "table";  // also a cycle; the root rule is checked first
  EXPECT_INVALID(noRoot, "exactly one root");

  MachineDefinition wrongName = fixtures::genericHaasVmc();
  link(wrongName, "base")->name = "frame";
  link(wrongName, "saddle")->parent = "frame";
  link(wrongName, "head")->parent = "frame";
  EXPECT_INVALID(wrongName, "named \"base\"");

  MachineDefinition movingBase = fixtures::genericHaasVmc();
  link(movingBase, "base")->joint.type = JointType::kLinear;
  EXPECT_INVALID(movingBase, "fixed joint");
}

CAM_TEST(MachineValidate, MissingParent) {
  MachineDefinition m = fixtures::genericHaasVmc();
  link(m, "table")->parent = "carriage";
  EXPECT_INVALID(m, "missing parent \"carriage\"");
}

CAM_TEST(MachineValidate, Cycle) {
  MachineDefinition m = fixtures::genericHaasVmc();
  link(m, "saddle")->parent = "table";  // saddle <-> table, detached from base
  EXPECT_INVALID(m, "cycle");
}

CAM_TEST(MachineValidate, NamesUnique) {
  MachineDefinition dup = fixtures::genericHaasVmc();
  link(dup, "head")->name = "saddle";
  EXPECT_INVALID(dup, "duplicate link name \"saddle\"");
  MachineDefinition empty = fixtures::genericHaasVmc();
  link(empty, "head")->name = "";
  EXPECT_INVALID(empty, "empty name");
}

CAM_TEST(MachineValidate, Addresses) {
  MachineDefinition dup = fixtures::genericHaasVmc();
  link(dup, "head")->address = "X";
  EXPECT_INVALID(dup, "duplicate address X");

  MachineDefinition onFixed = fixtures::genericHaasVmc();
  link(onFixed, "base")->address = "W";
  EXPECT_INVALID(onFixed, "on a fixed joint");

  MachineDefinition badLetter = fixtures::genericHaasVmc();
  link(badLetter, "head")->address = "Q";
  EXPECT_INVALID(badLetter, "expected one of");
}

CAM_TEST(MachineValidate, Joints) {
  MachineDefinition notUnit = fixtures::genericHaasVmc();
  link(notUnit, "head")->joint.axis = {0, 0, 2};
  EXPECT_INVALID(notUnit, "not a unit vector");

  MachineDefinition minMax = fixtures::genericTrunnionAC();
  std::swap(link(minMax, "cradle")->joint.min, link(minMax, "cradle")->joint.max);
  EXPECT_INVALID(minMax, "min must not exceed max");

  // A continuous joint's limits are ignored.
  MachineDefinition continuous = fixtures::genericTrunnionAC();
  link(continuous, "platter")->joint.min = 1.0;
  link(continuous, "platter")->joint.max = -1.0;
  CAM_EXPECT(validate(continuous).ok());

  MachineDefinition continuousLinear = fixtures::genericHaasVmc();
  link(continuousLinear, "head")->joint.continuous = true;
  EXPECT_INVALID(continuousLinear, "continuous is only allowed on rotary");
}

CAM_TEST(MachineValidate, SpindleAndWorkpieceLinks) {
  MachineDefinition noSpindle = fixtures::genericHaasVmc();
  noSpindle.spindle.link = "quill";
  EXPECT_INVALID(noSpindle, "spindle link \"quill\"");

  MachineDefinition noWork = fixtures::genericHaasVmc();
  noWork.workpieceLink = "";
  EXPECT_INVALID(noWork, "workpiece link");

  MachineDefinition same = fixtures::genericHaasVmc();
  same.workpieceLink = "head";
  EXPECT_INVALID(same, "must differ");

  MachineDefinition badDirection = fixtures::genericHaasVmc();
  badDirection.spindle.toolDirection = {0, 0, 0};
  EXPECT_INVALID(badDirection, "tool direction");
}

CAM_TEST(MachineValidate, XyzJointsAgreeWithLimits) {
  MachineDefinition travel = fixtures::genericHaasVmc();
  travel.x.min = -700.0;  // joint still says -762
  EXPECT_INVALID(travel, "joint addressed X");

  MachineDefinition rate = fixtures::genericHaasVmc();
  link(rate, "head")->joint.rapidRate = 1000.0;
  EXPECT_INVALID(rate, "joint addressed Z");

  MachineDefinition rotaryX = fixtures::genericHaasVmc();
  link(rotaryX, "table")->joint.type = JointType::kRotary;
  EXPECT_INVALID(rotaryX, "must be linear");
}

CAM_TEST(MachineValidate, Bodies) {
  MachineDefinition missingLink = fixtures::genericHaasVmc();
  missingLink.bodies[0].link = "column";
  EXPECT_INVALID(missingLink, "missing link \"column\"");

  MachineDefinition badMesh = fixtures::genericHaasVmc();
  badMesh.bodies[0].mesh.indices.push_back(999);
  EXPECT_INVALID(badMesh, "structurally invalid mesh");

  MachineDefinition dup = fixtures::genericHaasVmc();
  dup.bodies[1].name = dup.bodies[0].name;
  EXPECT_INVALID(dup, "duplicate body name");

  MachineDefinition badFrame = fixtures::genericHaasVmc();
  badFrame.bodies[0].placement.x = {2, 0, 0};
  EXPECT_INVALID(badFrame, "placement");
}

CAM_TEST(MachineValidate, KinematicTypeMatchesTree) {
  // A rotary on the tool side is wrong for kTableTable.
  MachineDefinition toolRotary = fixtures::genericTrunnionAC();
  Link bHead;
  bHead.name = "b_head";
  bHead.parent = "head";
  bHead.address = "B";
  bHead.joint.type = JointType::kRotary;
  bHead.joint.axis = {0, 1, 0};
  bHead.joint.min = -1.0;
  bHead.joint.max = 1.0;
  toolRotary.links.push_back(bHead);
  toolRotary.spindle.link = "b_head";
  EXPECT_INVALID(toolRotary, "table-table");

  // Without the C platter, the same tree is a head-table machine (B on the head, A on the table).
  MachineDefinition headTable = toolRotary;
  std::erase_if(headTable.links, [](const Link& l) { return l.name == "platter"; });
  std::erase_if(headTable.bodies, [](const MachineBody& b) { return b.link == "platter"; });
  headTable.workpieceLink = "cradle";
  headTable.kinematicType = KinematicType::kHeadTable;
  CAM_EXPECT(validate(headTable).ok());

  // kThreeAxis with a rotary on the path.
  MachineDefinition threeAxis = fixtures::genericTrunnionAC();
  threeAxis.kinematicType = KinematicType::kThreeAxis;
  EXPECT_INVALID(threeAxis, "three-axis");

  // One table rotary: four-axis table, not table-table.
  MachineDefinition fourAxis = fixtures::genericTrunnionAC();
  fourAxis.workpieceLink = "cradle";
  EXPECT_INVALID(fourAxis, "table-table");
  fourAxis.kinematicType = KinematicType::kFourAxisTable;
  CAM_EXPECT(validate(fourAxis).ok());

  // Two rotaries on the tool side: head-head.
  MachineDefinition headHead = fixtures::genericTrunnionAC();
  link(headHead, "cradle")->parent = "head";
  headHead.workpieceLink = "table_x";
  headHead.kinematicType = KinematicType::kHeadHead;
  headHead.spindle.link = "platter";
  CAM_EXPECT(validate(headHead).ok());

  // X/Y/Z must be on the chain.
  MachineDefinition noZ = fixtures::genericHaasVmc();
  link(noZ, "head")->address = "W";
  noZ.z = {};
  EXPECT_INVALID(noZ, "addressed Z");
}
