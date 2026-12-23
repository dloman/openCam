// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
// Forward kinematics (package V4) on the RFC 0007 fixtures, against poses computed by hand.
#include <cmath>

#include "engine/fixtures/fixtures.h"
#include "engine/sim/machine/kinematics.h"
#include "engine/testing/cam_test.h"
#include "engine/types/units.h"

using namespace cam;
using namespace cam::sim::machine;

namespace {
constexpr double kMm = 1e-9, kRad = 1e-12;

void expectFrame(const Frame& f, Vec3 origin, Vec3 x, Vec3 y, Vec3 z) {
  CAM_EXPECT_NEAR(f.origin.x, origin.x, kMm);
  CAM_EXPECT_NEAR(f.origin.y, origin.y, kMm);
  CAM_EXPECT_NEAR(f.origin.z, origin.z, kMm);
  for (auto [a, b] : {std::pair{f.x, x}, std::pair{f.y, y}, std::pair{f.z, z}}) {
    CAM_EXPECT_NEAR(a.x, b.x, kRad);
    CAM_EXPECT_NEAR(a.y, b.y, kRad);
    CAM_EXPECT_NEAR(a.z, b.z, kRad);
  }
}
}  // namespace

CAM_TEST(Kinematics, VmcHomeIsIdentity) {
  auto k = KinematicModel::create(fixtures::genericHaasVmc());
  CAM_ASSERT(k.ok());
  auto p = k.value().linkPoses({{"X", 0}, {"Y", 0}, {"Z", 0}});
  CAM_ASSERT(p.ok());
  for (const auto& f : p.value()) expectFrame(f, {0, 0, 0}, {1, 0, 0}, {0, 1, 0}, {0, 0, 1});
  CAM_EXPECT(k.value().pureTranslation());
  CAM_EXPECT(k.value().addresses() == (std::vector<std::string>{"Y", "X", "Z"}));
}

CAM_TEST(Kinematics, VmcTableMovesOppositeToProgram) {
  auto k = KinematicModel::create(fixtures::genericHaasVmc()).value();
  const JointValues q{{"X", -381.25}, {"Y", -203.5}, {"Z", -123.0}};
  // Table axis (-1,0,0) on the saddle (0,-1,0): table translation (381.25, 203.5, 0).
  expectFrame(k.linkPose("table", q).value(), {381.25, 203.5, 0}, {1, 0, 0}, {0, 1, 0}, {0, 0, 1});
  expectFrame(k.linkPose("saddle", q).value(), {0, 203.5, 0}, {1, 0, 0}, {0, 1, 0}, {0, 0, 1});
  expectFrame(k.linkPose("head", q).value(), {0, 0, -123.0}, {1, 0, 0}, {0, 1, 0}, {0, 0, 1});
  expectFrame(k.linkPose("base", q).value(), {0, 0, 0}, {1, 0, 0}, {0, 1, 0}, {0, 0, 1});
  // Relative motion of the gauge point on the table: +X program = +X tool relative to the part.
  const Frame rel = compose(inverse(k.linkPose("table", q).value()), k.linkPose("head", q).value());
  CAM_EXPECT_NEAR(rel.origin.x, -381.25, kMm);
  CAM_EXPECT_NEAR(rel.origin.y, -203.5, kMm);
  CAM_EXPECT_NEAR(rel.origin.z, -123.0, kMm);
  CAM_EXPECT(k.rigidlyConnected(0, 0));
  CAM_EXPECT(!k.rigidlyConnected(k.linkIndex("table"), k.linkIndex("head")));
}

CAM_TEST(Kinematics, VmcRejectsMissingOrUnknownAddress) {
  auto k = KinematicModel::create(fixtures::genericHaasVmc()).value();
  CAM_EXPECT(!k.linkPoses({{"X", 0}, {"Y", 0}}).ok());
  CAM_EXPECT(!k.linkPoses({{"X", 0}, {"Y", 0}, {"Z", 0}, {"A", 0}}).ok());
  CAM_EXPECT(!k.linkPoses({{"X", std::nan("")}, {"Y", 0}, {"Z", 0}}).ok());
}

CAM_TEST(Kinematics, TrunnionPlatterPose) {
  auto k = KinematicModel::create(fixtures::genericTrunnionAC()).value();
  CAM_EXPECT(!k.pureTranslation());
  const double A = degToRad(-90.0), C = degToRad(90.0);
  const JointValues q{{"X", -100}, {"Y", -50}, {"Z", -10}, {"A", A}, {"C", C}};
  // pose = T(100, 50, 0) * Rx(A about pivot (-381,-203,-760)) * Rz(C about (-381,-203,-610)).
  // Rx(-90): (x, y, z) -> (x, z, -y) about the pivot; Rz(90): (x, y, z) -> (-y, x, z).
  const Frame platter = k.linkPose("platter", q).value();
  // Axes: Rx(-90) Rz(90) e_x = Rx(-90) e_y = (0, 0, -1); e_y -> Rx(-90)(-e_x) = (-1, 0, 0);
  // e_z -> Rx(-90) e_z = (0, 1, 0).
  // Origin: Rz about c: o1 = c - Rz c = (-381 - 203, -203 + 381, 0) = (-584, 178, 0).
  // Rx about p: Rx(o1) + (p - Rx p): Rx(-584,178,0) = (-584, 0, -178); p - Rx p =
  // (-381,-203,-760) - (-381,-760,203) = (0, 557, -963) -> (-584, 557, -1141); + (100, 50, 0).
  expectFrame(platter, {-484, 607, -1141}, {0, 0, -1}, {-1, 0, 0}, {0, 1, 0});
  // The platter centre stays on the C axis and turns with A about the pivot: 150 mm from it.
  const Vec3 centre = platter.toParent({-381, -203, -610});
  CAM_EXPECT_NEAR(centre.x, -381 + 100, kMm);
  CAM_EXPECT_NEAR(centre.y, -203 + 50 + 150, kMm);  // Rx(-90) turns (0,0,150) into (0,150,0)
  CAM_EXPECT_NEAR(centre.z, -760, kMm);
  expectFrame(k.linkPose("head", q).value(), {0, 0, -10}, {1, 0, 0}, {0, 1, 0}, {0, 0, 1});
  const Frame cradle = k.linkPose("cradle", q).value();
  // Cradle = T(100, 50, 0) * Rx(-90 about p): origin (100, 50, 0) + (p - Rx p) = (100, 607, -963).
  expectFrame(cradle, {100, 607, -963}, {1, 0, 0}, {0, 0, -1}, {0, 1, 0});
}

CAM_TEST(Kinematics, TrunnionContinuousCWindsUp) {
  auto k = KinematicModel::create(fixtures::genericTrunnionAC()).value();
  const JointValues a{{"X", 0}, {"Y", 0}, {"Z", 0}, {"A", 0.3}, {"C", 0.25}};
  const JointValues b{{"X", 0}, {"Y", 0}, {"Z", 0}, {"A", 0.3}, {"C", 0.25 + 2 * kPi}};
  const Frame fa = k.linkPose("platter", a).value(), fb = k.linkPose("platter", b).value();
  CAM_EXPECT(nearlyEqual(fa.origin, fb.origin, 1e-9));
  CAM_EXPECT(nearlyEqual(fa.x, fb.x, 1e-12));
  CAM_EXPECT(nearlyEqual(fa.z, fb.z, 1e-12));
}

CAM_TEST(Kinematics, FrameAlgebra) {
  const Frame r = rotationAbout({0, 0, 1}, {1, 2, 3}, 0.7);
  const Frame t = compose(Frame::translation({5, -1, 2}), r);
  const Frame id = compose(t, inverse(t));
  expectFrame(id, {0, 0, 0}, {1, 0, 0}, {0, 1, 0}, {0, 0, 1});
  const Vec3 p{4, -2, 9};
  CAM_EXPECT(nearlyEqual(inverse(t).toParent(t.toParent(p)), p, 1e-12));
  CAM_EXPECT(nearlyEqual(r.toParent({1, 2, 7}), Vec3{1, 2, 7}, 1e-12));  // points on the axis stay
}
