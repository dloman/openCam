// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
// Tests for the FCL CollisionWorld adapter: the port conformance suite, plus what the fake
// cannot express (rotated poses, conservative revolved tessellation, mesh validation), and
// seeded property tests against the fake on boxes (both exact there).
#include <cmath>
#include <cstdint>
#include <memory>
#include <thread>
#include <vector>

#include "engine/adapters/fcl/fcl_collision_world.h"
#include "engine/conformance/collision_world_conformance.h"
#include "engine/fakes/fake_collision_world.h"
#include "engine/testing/cam_test.h"
#include "engine/types/frame.h"
#include "engine/types/units.h"

using namespace cam;
using adapters::makeFclCollisionWorld;
using conformance::boxMesh;
using conformance::cylinderMesh;

namespace {

CollisionGeometry meshGeom(Mesh m) {
  CollisionGeometry g;
  g.mesh = std::move(m);
  return g;
}

CollisionGeometry revolvedGeom(std::vector<Vec2> p) {
  CollisionGeometry g;
  g.kind = CollisionGeometry::Kind::kRevolved;
  g.profile = std::move(p);
  return g;
}

double winding(const Mesh& m, Vec3 p) {
  double sum = 0;
  for (std::size_t k = 0; k < m.indices.size(); k += 3) {
    const Vec3 a = m.vertices[m.indices[k]] - p, b = m.vertices[m.indices[k + 1]] - p,
               c = m.vertices[m.indices[k + 2]] - p;
    const double la = norm(a), lb = norm(b), lc = norm(c);
    const double num = dot(a, cross(b, c));
    const double den = la * lb * lc + dot(a, b) * lc + dot(b, c) * la + dot(c, a) * lb;
    sum += 2.0 * std::atan2(num, den);
  }
  return sum / (4.0 * kPi);
}

// Portable seeded generator (no std distributions: their output is implementation-defined).
struct Lcg {
  std::uint64_t s;
  double next() {  // [0, 1)
    s = s * 6364136223846793005ull + 1442695040888963407ull;
    return static_cast<double>(s >> 11) * (1.0 / 9007199254740992.0);
  }
  double in(double lo, double hi) { return lo + (hi - lo) * next(); }
};

Mesh randomBox(Lcg& g, double span) {
  const Vec3 lo{g.in(-span, span), g.in(-span, span), g.in(-span, span)};
  return boxMesh(lo, lo + Vec3{g.in(1, 20), g.in(1, 20), g.in(1, 20)});
}

}  // namespace

CAM_TEST(FclCollisionWorld, CircumscribedSidesBound) {
  for (double r : {0.5, 3.0, 20.0, 63.5, 250.0}) {
    const int n = adapters::circumscribedSides(r, 0.01);
    CAM_EXPECT(n >= 16);
    CAM_EXPECT(r * (1.0 / std::cos(kPi / n) - 1.0) <= 0.01);
    if (n > 16) CAM_EXPECT(r * (1.0 / std::cos(kPi / (n - 1)) - 1.0) > 0.01);  // smallest such n
  }
}

CAM_TEST(FclCollisionWorld, RevolvedTessellationIsConservativeAndTight) {
  // Stepped tool and a tapered holder (cone segments), ordered both ways.
  const std::vector<std::vector<Vec2>> profiles = {
      {{0, 0}, {3, 0}, {3, 25}, {8, 25}, {8, 40}, {20, 40}, {20, 80}, {0, 80}},
      {{4, 10}, {12, 30}, {12, 45}, {31.75, 50}, {31.75, 70}},
      {{31.75, 70}, {31.75, 50}, {12, 45}, {12, 30}, {4, 10}},
  };
  for (const auto& prof : profiles) {
    auto m = adapters::tessellateRevolved(prof, 0.01);
    CAM_ASSERT(m.ok());
    CAM_EXPECT(signedVolume(m.value()) > 0);
    // True radius at height z along each segment, sampled densely in z and angle.
    for (std::size_t i = 0; i + 1 < prof.size(); ++i) {
      const Vec2 a = prof[i], b = prof[i + 1];
      if (a.y == b.y) continue;
      for (int s = 1; s < 8; ++s) {
        const double f = s / 8.0;
        const double z = a.y + (b.y - a.y) * f, r = a.x + (b.x - a.x) * f;
        for (int k = 0; k < 97; ++k) {
          const double th = 2.0 * kPi * k / 97.0;
          const Vec3 dir{std::cos(th), std::sin(th), 0};
          // Just inside the true surface: inside the tessellation (conservative).
          CAM_EXPECT(winding(m.value(), Vec3{0, 0, z} + dir * (r - 1e-6)) > 0.5);
          // Farther out than the stated over-size: outside the tessellation (tight).
          CAM_EXPECT(winding(m.value(), Vec3{0, 0, z} + dir * (r + 0.01 + 1e-6)) < 0.5);
        }
      }
    }
  }
  CAM_EXPECT(!adapters::tessellateRevolved({{0, 0}, {0, 10}}).ok());  // no volume
  CAM_EXPECT(!adapters::tessellateRevolved({{1, 0}}).ok());
}

CAM_TEST(FclCollisionWorld, RotatedPoses) {
  auto w = makeFclCollisionWorld();
  auto a = w->addBody("cube", meshGeom(boxMesh({-5, -5, -5}, {5, 5, 5})), 0);
  auto b = w->addBody("bar", meshGeom(boxMesh({10, -1, -1}, {20, 1, 1})), 0);
  CAM_ASSERT(a.ok() && b.ok());
  Frame r;
  r.x = {std::cos(kPi / 4), std::sin(kPi / 4), 0};
  r.y = {-std::sin(kPi / 4), std::cos(kPi / 4), 0};
  CAM_ASSERT(w->setPose(a.value(), r).ok());
  auto q = w->query(1e6);
  CAM_ASSERT(q.ok() && q.value().size() == 1);
  CAM_EXPECT_NEAR(q.value()[0].distance, 10.0 - 5.0 * std::sqrt(2.0), 1e-9);
  CAM_EXPECT_NEAR(q.value()[0].pointOnFirst.x, 5.0 * std::sqrt(2.0), 1e-9);
  CAM_EXPECT_NEAR(q.value()[0].pointOnSecond.x, 10.0, 1e-9);
  // A rotated body may still translate in a sweep (same axes at both ends).
  Frame to = r;
  to.origin = {10, 0, 0};
  auto s = w->sweep(a.value(), r, to, 0.0);
  CAM_ASSERT(s.ok() && s.value().has_value());
  const double tTrue = (10.0 - 5.0 * std::sqrt(2.0)) / 10.0;
  CAM_EXPECT(s.value()->t <= tTrue + 1e-12 && s.value()->t >= tTrue - 1e-6);
}

CAM_TEST(FclCollisionWorld, MeshValidation) {
  auto w = makeFclCollisionWorld();
  Mesh open = boxMesh({0, 0, 0}, {1, 1, 1});
  open.indices.resize(open.indices.size() - 6);
  auto r = w->addBody("open", meshGeom(open), 0);
  CAM_EXPECT(!r.ok() && r.error().code == ErrorCode::kInvalidArgument);
  Mesh inward = boxMesh({0, 0, 0}, {1, 1, 1});
  for (std::size_t k = 0; k < inward.indices.size(); k += 3) std::swap(inward.indices[k + 1], inward.indices[k + 2]);
  r = w->addBody("inward", meshGeom(inward), 0);
  CAM_EXPECT(!r.ok() && r.error().code == ErrorCode::kInvalidArgument);
  // Unwelded (every triangle has its own vertices, as in STL files) is accepted.
  const Mesh box = boxMesh({0, 0, 0}, {1, 1, 1});
  Mesh soup;
  for (auto i : box.indices) {
    soup.indices.push_back(static_cast<std::uint32_t>(soup.vertices.size()));
    soup.vertices.push_back(box.vertices[i]);
  }
  r = w->addBody("soup", meshGeom(soup), 0);
  CAM_EXPECT(r.ok());
  // Two separate shells in one body (a vise with two jaws): a body inside the second shell
  // with no surface contact is still found.
  Mesh jaws = boxMesh({10, 0, 0}, {20, 10, 10});
  const Mesh second = boxMesh({30, 0, 0}, {40, 10, 10});
  for (auto i : second.indices) jaws.indices.push_back(i + 8);
  jaws.vertices.insert(jaws.vertices.end(), second.vertices.begin(), second.vertices.end());
  auto j = w->addBody("jaws", meshGeom(jaws), 0);
  auto pin = w->addBody("pin", meshGeom(boxMesh({34, 4, 4}, {36, 6, 6})), 0);
  CAM_ASSERT(j.ok() && pin.ok());
  auto q = w->query(0.0);
  CAM_ASSERT(q.ok());
  bool found = false;
  for (const auto& p : q.value())
    if (p.first == j.value() && p.second == pin.value()) found = p.penetrating && p.distance == 0.0;
  CAM_EXPECT(found);
}

CAM_TEST(FclCollisionWorld, PropertyBoxesMatchFake) {
  Lcg g{20261221};
  int contacts = 0;
  for (int iter = 0; iter < 60; ++iter) {
    auto fcl = makeFclCollisionWorld();
    fakes::FakeCollisionWorld fake;
    std::vector<Mesh> boxes;
    for (int i = 0; i < 4; ++i) boxes.push_back(randomBox(g, 30));
    for (int i = 0; i < 4; ++i) {
      const std::string name = "b" + std::to_string(i);
      CAM_ASSERT(fcl->addBody(name, meshGeom(boxes[i]), 0).ok());
      CAM_ASSERT(fake.addBody(name, meshGeom(boxes[i]), 0).ok());
    }
    const double clearance = g.in(0, 3);
    auto qa = fcl->query(1e6);
    auto qb = fake.query(1e6);
    CAM_ASSERT(qa.ok() && qb.ok() && qa.value().size() == qb.value().size());
    for (std::size_t k = 0; k < qa.value().size(); ++k) {
      CAM_EXPECT(qa.value()[k].first == qb.value()[k].first && qa.value()[k].second == qb.value()[k].second);
      CAM_EXPECT_NEAR(qa.value()[k].distance, qb.value()[k].distance, 1e-6);
      if (qb.value()[k].distance > 1e-6) CAM_EXPECT(qa.value()[k].penetrating == qb.value()[k].penetrating);
      if (qb.value()[k].penetrating) CAM_EXPECT(qa.value()[k].penetrating);
    }
    const Frame from = Frame::translation({g.in(-40, 40), g.in(-40, 40), g.in(-40, 40)});
    const Frame to = Frame::translation({g.in(-40, 40), g.in(-40, 40), g.in(-40, 40)});
    auto sa = fcl->sweep(CollisionBodyId{1}, from, to, clearance);
    auto sb = fake.sweep(CollisionBodyId{1}, from, to, clearance);
    CAM_ASSERT(sa.ok() && sb.ok());
    CAM_EXPECT(sa.value().has_value() == sb.value().has_value());
    if (sa.value() && sb.value()) {
      ++contacts;
      CAM_EXPECT(sa.value()->t <= sb.value()->t + 1e-9);
      CAM_EXPECT(sa.value()->t >= sb.value()->t - 1e-6);
    }
  }
  CAM_EXPECT(contacts >= 10);  // the property test exercised real contacts
}

CAM_TEST(FclCollisionWorld, PropertyCylindersBracketedByFake) {
  // The fake treats a 64-gon prism as its circumscribed cylinder (a slightly larger solid), so
  // fake distance <= FCL distance <= fake distance + the polygons' sagittas, and a sweep contact
  // FCL finds is also found by the fake, no later.
  Lcg g{42};
  const double sag = 1.0 - std::cos(kPi / 64);
  int contacts = 0;
  for (int iter = 0; iter < 60; ++iter) {
    auto fcl = makeFclCollisionWorld();
    fakes::FakeCollisionWorld fake;
    std::vector<double> radius;
    for (int i = 0; i < 4; ++i) {
      Mesh m;
      if (i % 2 == 0) {
        radius.push_back(g.in(1, 12));
        m = cylinderMesh({g.in(-30, 30), g.in(-30, 30), g.in(-30, 30)}, radius.back(), g.in(2, 30));
      } else {
        radius.push_back(0);
        m = randomBox(g, 30);
      }
      const std::string name = "b" + std::to_string(i);
      CAM_ASSERT(fcl->addBody(name, meshGeom(m), 0).ok());
      CAM_ASSERT(fake.addBody(name, meshGeom(m), 0).ok());
    }
    auto qa = fcl->query(1e6);
    auto qb = fake.query(1e6);
    CAM_ASSERT(qa.ok() && qb.ok() && qa.value().size() == qb.value().size());
    for (std::size_t k = 0; k < qa.value().size(); ++k) {
      const auto& a = qa.value()[k];
      const auto& b = qb.value()[k];
      const double slack = (radius[a.first.value - 1] + radius[a.second.value - 1]) * sag;
      CAM_EXPECT(a.distance >= b.distance - 1e-6);
      CAM_EXPECT(a.distance <= b.distance + slack + 1e-6);
    }
    const double clearance = g.in(0, 3);
    const Frame from = Frame::translation({g.in(-40, 40), g.in(-40, 40), g.in(-40, 40)});
    const Frame to = Frame::translation({g.in(-40, 40), g.in(-40, 40), g.in(-40, 40)});
    auto sa = fcl->sweep(CollisionBodyId{1}, from, to, clearance);
    auto sb = fake.sweep(CollisionBodyId{1}, from, to, clearance);
    CAM_ASSERT(sa.ok() && sb.ok());
    if (sa.value()) {
      ++contacts;
      CAM_EXPECT(sb.value().has_value());
      if (sb.value()) CAM_EXPECT(sa.value()->t >= sb.value()->t - 1e-6);
    }
  }
  CAM_EXPECT(contacts >= 10);
}

CAM_TEST(FclCollisionWorld, ConcurrentConstQueries) {
  auto w = makeFclCollisionWorld();
  Lcg g{7};
  for (int i = 0; i < 12; ++i) CAM_ASSERT(w->addBody("b" + std::to_string(i), meshGeom(randomBox(g, 40)), 0).ok());
  CAM_ASSERT(w->addBody("tool", revolvedGeom({{0, 0}, {3, 0}, {3, 25}, {20, 25}, {20, 60}, {0, 60}}), 0).ok());
  auto ref = w->query(5.0);
  CAM_ASSERT(ref.ok());
  std::vector<std::vector<Proximity>> got(4);
  std::vector<std::thread> threads;
  for (int k = 0; k < 4; ++k)
    threads.emplace_back([&, k] {
      auto r = w->query(5.0);
      if (r.ok()) got[k] = r.value();
    });
  for (auto& t : threads) t.join();
  for (const auto& r : got) {
    CAM_ASSERT(r.size() == ref.value().size());
    for (std::size_t i = 0; i < r.size(); ++i) {
      CAM_EXPECT(r[i].first == ref.value()[i].first && r[i].second == ref.value()[i].second);
      CAM_EXPECT(r[i].distance == ref.value()[i].distance);
    }
  }
}

// Fast paths (soup culling, BVH walk with early exit, quick pair test) against the reference
// path: seeded sweeps of revolved tools and a mesh body past boxes and a stepped block, many
// in contact, at several clearances. Results must be equal in every field.
CAM_TEST(FclCollisionWorld, FastPathsMatchReference) {
  Lcg g{20261222};
  int contacts = 0, clear = 0;
  for (int trial = 0; trial < 40; ++trial) {
    std::unique_ptr<CollisionWorld> w[2] = {makeFclCollisionWorld(adapters::FclOptions{.fastPaths = true}),
                                            makeFclCollisionWorld(adapters::FclOptions{.fastPaths = false})};
    CollisionBodyId tool[2], spindle[2];
    const double r = g.in(1, 15);
    const std::vector<Vec2> profile = {{r, 0}, {r, g.in(5, 30)}, {g.in(r, 30), 40}, {g.in(r, 30), 60}};
    for (int k = 0; k < 2; ++k) {
      Lcg h = g;   // same geometry in both worlds
      CAM_ASSERT(w[k]->addBody("block", meshGeom(boxMesh({h.in(-40, 0), h.in(-40, 0), -30}, {h.in(5, 40), h.in(5, 40), 0})), 0).ok());
      CAM_ASSERT(w[k]->addBody("jaw", meshGeom(boxMesh({-60, h.in(40, 50), -40}, {60, 70, h.in(-5, 20)})), 0).ok());
      CAM_ASSERT(w[k]->addBody("post", meshGeom(cylinderMesh({h.in(-50, 50), -50, -40}, 6, 60, 48)), 0).ok());
      auto t = w[k]->addBody("tool", revolvedGeom(profile), 7);
      auto n = w[k]->addBody("nose", meshGeom(cylinderMesh({0, 0, 60}, 40, 50, 64)), 7);
      CAM_ASSERT(t.ok() && n.ok());
      tool[k] = t.value();
      spindle[k] = n.value();
    }
    for (int i = 0; i < 7; ++i) g.next();   // past the geometry draws (block 4, jaw 2, post 1)
    for (int q = 0; q < 6; ++q) {
      const Vec3 a{g.in(-70, 70), g.in(-70, 80), g.in(-20, 40)}, b{g.in(-70, 70), g.in(-70, 80), g.in(-20, 40)};
      const double clearance = q % 3 == 0 ? 0.0 : g.in(0, 3);
      const CollisionBodyId moving = q % 2 == 0 ? tool[0] : spindle[0];
      Result<std::optional<SweepContact>> res[2] = {
          w[0]->sweep(moving, Frame::translation(a), Frame::translation(b), clearance),
          w[1]->sweep(moving, Frame::translation(a), Frame::translation(b), clearance)};
      CAM_ASSERT(res[0].ok() && res[1].ok());
      CAM_EXPECT(res[0].value().has_value() == res[1].value().has_value());
      if (!res[0].value() || !res[1].value()) {
        ++clear;
        continue;
      }
      ++contacts;
      const SweepContact &x = *res[0].value(), &y = *res[1].value();
      CAM_EXPECT(x.t == y.t);
      CAM_EXPECT(x.at.first == y.at.first && x.at.second == y.at.second);
      CAM_EXPECT(x.at.distance == y.at.distance && x.at.penetrating == y.at.penetrating);
      CAM_EXPECT(x.at.pointOnFirst == y.at.pointOnFirst && x.at.pointOnSecond == y.at.pointOnSecond);
    }
    // The static query has no fast path, but it must agree too after the sweeps.
    auto q0 = w[0]->query(1.0), q1 = w[1]->query(1.0);
    CAM_ASSERT(q0.ok() && q1.ok());
    CAM_EXPECT(q0.value().size() == q1.value().size());
  }
  CAM_EXPECT(contacts > 20 && clear > 20);
}

// Review finding 6: a sweep with clearance 0 ending at a gap below kContactEps (1e-9 mm). The
// static query calls such a gap contact (distance <= 1e-9 is reported as 0), so the sweep must
// too, on both the fast and the reference path.
CAM_TEST(ReviewFcl, SweepEndTouchWithinContactEps) {
  for (bool fast : {true, false}) {
    auto w = makeFclCollisionWorld(adapters::FclOptions{fast});
    auto a = w->addBody("tool", meshGeom(boxMesh({0, 0, 0}, {1, 1, 1})), 0).value();
    w->addBody("wall", meshGeom(boxMesh({2.0 + 1e-10, -5, -5}, {3, 5, 5})), 0).value();
    auto s = w->sweep(a, Frame::translation({0, 0, 0}), Frame::translation({1, 0, 0}), 0.0);
    CAM_ASSERT(s.ok());
    CAM_ASSERT(w->setPose(a, Frame::translation({1, 0, 0})).ok());
    auto q = w->query(0.0);
    CAM_ASSERT(q.ok());
    CAM_EXPECT(!q.value().empty());
    CAM_EXPECT(s.value().has_value() == !q.value().empty());
  }
}

int main(int argc, char** argv) {
  conformance::registerCollisionWorldSuite("fcl", [] { return makeFclCollisionWorld(); });
  conformance::registerCollisionWorldSuite("fcl-reference",
                                           [] { return makeFclCollisionWorld(adapters::FclOptions{.fastPaths = false}); });
  return testing::runAllTests(argc, argv);
}
