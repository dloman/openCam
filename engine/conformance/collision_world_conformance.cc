// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
#include "engine/conformance/collision_world_conformance.h"

#include <cmath>
#include <cstdint>
#include <optional>
#include <utility>
#include <vector>

#include "engine/testing/cam_test.h"
#include "engine/types/frame.h"
#include "engine/types/units.h"

namespace cam::conformance {

Mesh boxMesh(Vec3 lo, Vec3 hi) {
  Mesh m;
  for (int i = 0; i < 8; ++i)
    m.vertices.push_back({(i & 1) ? hi.x : lo.x, (i & 2) ? hi.y : lo.y, (i & 4) ? hi.z : lo.z});
  m.indices = {0, 2, 3, 0, 3, 1,   // z min
               4, 5, 7, 4, 7, 6,   // z max
               0, 1, 5, 0, 5, 4,   // y min
               2, 6, 7, 2, 7, 3,   // y max
               0, 4, 6, 0, 6, 2,   // x min
               1, 3, 7, 1, 7, 5};  // x max
  return m;
}

Mesh cylinderMesh(Vec3 base, double radius, double height, int segments) {
  Mesh m;
  const auto n = static_cast<std::uint32_t>(segments < 3 ? 3 : segments);
  for (int level = 0; level < 2; ++level)
    for (std::uint32_t k = 0; k < n; ++k) {
      const double a = 2.0 * kPi * k / n;
      m.vertices.push_back({base.x + radius * std::cos(a), base.y + radius * std::sin(a),
                            base.z + (level ? height : 0.0)});
    }
  // sin(pi) is not exactly 0; put the vertex at angle pi exactly on the x axis line.
  if (n % 2 == 0) {
    m.vertices[n / 2].y = base.y;
    m.vertices[n + n / 2].y = base.y;
    m.vertices[n / 2].x = base.x - radius;
    m.vertices[n + n / 2].x = base.x - radius;
  }
  if (n % 4 == 0) {
    for (std::uint32_t level = 0; level < 2; ++level) {
      m.vertices[level * n + n / 4] = {base.x, base.y + radius, base.z + (level ? height : 0.0)};
      m.vertices[level * n + 3 * n / 4] = {base.x, base.y - radius, base.z + (level ? height : 0.0)};
    }
  }
  const std::uint32_t cb = 2 * n, ct = 2 * n + 1;
  m.vertices.push_back(base);
  m.vertices.push_back({base.x, base.y, base.z + height});
  for (std::uint32_t k = 0; k < n; ++k) {
    const std::uint32_t k1 = (k + 1) % n;
    const std::uint32_t b0 = k, b1 = k1, t0 = n + k, t1 = n + k1;
    m.indices.insert(m.indices.end(), {b0, b1, t1, b0, t1, t0, cb, b1, b0, ct, t0, t1});
  }
  return m;
}

Mesh sphereMesh(Vec3 centre, double radius, int rings, int segments) {
  Mesh m;
  const auto nr = static_cast<std::uint32_t>(rings < 2 ? 2 : rings);
  const auto ns = static_cast<std::uint32_t>(segments < 3 ? 3 : segments);
  m.vertices.push_back(centre + Vec3{0, 0, radius});
  for (std::uint32_t i = 1; i < nr; ++i) {
    const double th = kPi * i / nr;
    for (std::uint32_t k = 0; k < ns; ++k) {
      const double ph = 2.0 * kPi * k / ns;
      m.vertices.push_back(centre + Vec3{radius * std::sin(th) * std::cos(ph),
                                         radius * std::sin(th) * std::sin(ph), radius * std::cos(th)});
    }
  }
  const auto south = static_cast<std::uint32_t>(m.vertices.size());
  m.vertices.push_back(centre - Vec3{0, 0, radius});
  auto ring = [&](std::uint32_t i, std::uint32_t k) { return 1 + (i - 1) * ns + (k % ns); };
  for (std::uint32_t k = 0; k < ns; ++k) {
    m.indices.insert(m.indices.end(), {0u, ring(1, k), ring(1, k + 1)});
    for (std::uint32_t i = 1; i + 1 < nr; ++i) {
      const std::uint32_t u0 = ring(i, k), u1 = ring(i, k + 1), l0 = ring(i + 1, k), l1 = ring(i + 1, k + 1);
      m.indices.insert(m.indices.end(), {u0, l0, l1, u0, l1, u1});
    }
    m.indices.insert(m.indices.end(), {south, ring(nr - 1, k + 1), ring(nr - 1, k)});
  }
  return m;
}

namespace {

constexpr double kTol = 1e-6;

CollisionGeometry meshGeom(Mesh m) {
  CollisionGeometry g;
  g.kind = CollisionGeometry::Kind::kMesh;
  g.mesh = std::move(m);
  return g;
}

CollisionGeometry revolvedGeom(std::vector<Vec2> profile) {
  CollisionGeometry g;
  g.kind = CollisionGeometry::Kind::kRevolved;
  g.profile = std::move(profile);
  return g;
}

// A stepped tool assembly about local +z: cutter r3 (z 0..25), shank r8 (z 25..40), holder r20
// (z 40..80). Ordered from the tip to the top; ends closed by the axis.
std::vector<Vec2> toolProfile() {
  return {{0, 0}, {3, 0}, {3, 25}, {8, 25}, {8, 40}, {20, 40}, {20, 80}, {0, 80}};
}

CollisionBodyId add(CollisionWorld& w, const std::string& name, const CollisionGeometry& g, int group = 0) {
  auto r = w.addBody(name, g, group);
  if (!r.ok()) {
    testing::reportFailure(__FILE__, __LINE__, "addBody(" + name + ") failed: " + r.error().message);
    return {};
  }
  return r.value();
}

std::optional<Proximity> pair(const std::vector<Proximity>& ps, CollisionBodyId a, CollisionBodyId b) {
  if (b < a) std::swap(a, b);
  for (const auto& p : ps)
    if (p.first == a && p.second == b) return p;
  return std::nullopt;
}

// Single pair query with a large clearance.
std::optional<Proximity> queryPair(const CollisionWorld& w, CollisionBodyId a, CollisionBodyId b) {
  auto r = w.query(1e6);
  if (!r.ok()) {
    testing::reportFailure(__FILE__, __LINE__, "query failed: " + r.error().message);
    return std::nullopt;
  }
  return pair(r.value(), a, b);
}

Frame rotatedZ(double angle, Vec3 origin = {}) {
  Frame f;
  f.origin = origin;
  f.x = {std::cos(angle), std::sin(angle), 0};
  f.y = {-std::sin(angle), std::cos(angle), 0};
  f.z = {0, 0, 1};
  return f;
}

bool sameProximity(const Proximity& a, const Proximity& b) {
  return a.first == b.first && a.second == b.second && a.distance == b.distance &&
         a.penetrating == b.penetrating && a.pointOnFirst == b.pointOnFirst && a.pointOnSecond == b.pointOnSecond;
}

// Checks one pair: distance, penetrating flag, and (when separated) that the closest points are
// `distance` apart.
void expectPair(const CollisionWorld& w, CollisionBodyId a, CollisionBodyId b, double distance, bool penetrating,
                double tol = kTol) {
  auto p = queryPair(w, a, b);
  CAM_ASSERT(p.has_value());
  CAM_EXPECT(p->first < p->second);
  CAM_EXPECT_NEAR(p->distance, distance, tol);
  CAM_EXPECT(p->distance >= 0.0);
  if (p->penetrating != penetrating)
    testing::reportFailure(__FILE__, __LINE__,
                           "pair (" + std::to_string(a.value) + ", " + std::to_string(b.value) + "): penetrating is " +
                               (p->penetrating ? "true" : "false") + ", expected " + (penetrating ? "true" : "false"));
  if (distance > 0) CAM_EXPECT_NEAR(cam::distance(p->pointOnFirst, p->pointOnSecond), p->distance, tol);
}

}  // namespace

void registerCollisionWorldSuite(const std::string& name, CollisionWorldFactory make) {
  const std::string p = "CollisionWorld[" + name + "].";

  testing::registerTest(p + "IdsNamesAndErrors", [make] {
    auto w = make();
    const auto a = add(*w, "a", meshGeom(boxMesh({0, 0, 0}, {1, 1, 1})));
    const auto b = add(*w, "b", meshGeom(boxMesh({5, 0, 0}, {6, 1, 1})));
    CAM_EXPECT(a.value == 1);
    CAM_EXPECT(b.value == 2);
    CAM_EXPECT(w->name(b).ok() && w->name(b).value() == "b");
    CAM_EXPECT(!w->name(CollisionBodyId{7}).ok() && w->name(CollisionBodyId{7}).error().code == ErrorCode::kNotFound);
    CAM_EXPECT(!w->name(CollisionBodyId{}).ok());
    auto dup = w->addBody("a", meshGeom(boxMesh({9, 0, 0}, {10, 1, 1})), 0);
    CAM_EXPECT(!dup.ok() && dup.error().code == ErrorCode::kInvalidArgument);
    CAM_EXPECT(!w->setPose(CollisionBodyId{9}, Frame{}).ok());
    Frame bad;
    bad.x = {2, 0, 0};
    auto s = w->setPose(a, bad);
    CAM_EXPECT(!s.ok() && s.error().code == ErrorCode::kInvalidArgument);
    CAM_EXPECT(!w->ignorePair(a, a).ok());
    CAM_EXPECT(!w->ignorePair(a, CollisionBodyId{9}).ok());
    auto q = w->query(-1.0);
    CAM_EXPECT(!q.ok() && q.error().code == ErrorCode::kInvalidArgument);
    // Bad geometry: empty mesh, out-of-range index, negative radius in a profile.
    CAM_EXPECT(!w->addBody("empty", meshGeom(Mesh{}), 0).ok());
    Mesh broken = boxMesh({0, 0, 0}, {1, 1, 1});
    broken.indices[0] = 99;
    CAM_EXPECT(!w->addBody("broken", meshGeom(broken), 0).ok());
    CAM_EXPECT(!w->addBody("neg", revolvedGeom({{0, 0}, {-1, 0}, {-1, 5}, {0, 5}}), 0).ok());
    // Failed adds do not consume ids.
    const auto c = add(*w, "c", meshGeom(boxMesh({0, 5, 0}, {1, 6, 1})));
    CAM_EXPECT(c.value == 3);
  });

  testing::registerTest(p + "BoxBoxSeparated", [make] {
    auto w = make();
    const auto a = add(*w, "a", meshGeom(boxMesh({0, 0, 0}, {10, 10, 10})));
    const auto b = add(*w, "b", meshGeom(boxMesh({13, 2, 2}, {20, 8, 8})));
    const auto c = add(*w, "c", meshGeom(boxMesh({13, 14, 0}, {20, 20, 10})));  // diagonal, 3-4-5
    auto p = queryPair(*w, a, b);
    CAM_ASSERT(p.has_value());
    CAM_EXPECT_NEAR(p->distance, 3.0, kTol);
    CAM_EXPECT(!p->penetrating);
    CAM_EXPECT_NEAR(p->pointOnFirst.x, 10.0, kTol);   // a is first (lower id)
    CAM_EXPECT_NEAR(p->pointOnSecond.x, 13.0, kTol);
    CAM_EXPECT(p->pointOnFirst.y >= 2 - kTol && p->pointOnFirst.y <= 8 + kTol);
    expectPair(*w, a, c, 5.0, false);
    expectPair(*w, b, c, 6.0, false);
    // Clearance filter: only pairs with distance <= clearance.
    auto r = w->query(4.0);
    CAM_ASSERT(r.ok());
    CAM_EXPECT(r.value().size() == 1);
    CAM_EXPECT(pair(r.value(), a, b).has_value());
    r = w->query(2.999);
    CAM_ASSERT(r.ok());
    CAM_EXPECT(r.value().empty());
  });

  testing::registerTest(p + "BoxBoxTouchingAndPenetrating", [make] {
    auto w = make();
    const auto a = add(*w, "a", meshGeom(boxMesh({0, 0, 0}, {10, 10, 10})));
    const auto face = add(*w, "face", meshGeom(boxMesh({10, 2, 2}, {20, 8, 8})));
    const auto edge = add(*w, "edge", meshGeom(boxMesh({10, 10, -5}, {15, 15, 5})));
    const auto pen = add(*w, "pen", meshGeom(boxMesh({-5, 2, 9}, {5, 8, 12})));
    expectPair(*w, a, face, 0.0, false);
    expectPair(*w, a, edge, 0.0, false);
    expectPair(*w, a, pen, 0.0, true);
    // Touching is within clearance 0; a separated pair is not.
    auto r = w->query(0.0);
    CAM_ASSERT(r.ok());
    CAM_EXPECT(pair(r.value(), a, face).has_value());
    CAM_EXPECT(!pair(r.value(), face, pen).has_value());
  });

  testing::registerTest(p + "BoxInsideBox", [make] {
    // No surface contact at all: the inner box is entirely inside the outer one.
    auto w = make();
    const auto outer = add(*w, "outer", meshGeom(boxMesh({0, 0, 0}, {100, 100, 100})));
    const auto inner = add(*w, "inner", meshGeom(boxMesh({40, 40, 40}, {50, 50, 50})));
    expectPair(*w, outer, inner, 0.0, true);
  });

  testing::registerTest(p + "BoxCylinder", [make] {
    auto w = make();
    const auto cyl = add(*w, "cyl", meshGeom(cylinderMesh({0, 0, 0}, 5, 20)));
    const auto side = add(*w, "side", meshGeom(boxMesh({7, -3, 5}, {15, 3, 10})));
    const auto above = add(*w, "above", meshGeom(boxMesh({-3, -3, 23}, {3, 3, 30})));
    const auto corner = add(*w, "corner", meshGeom(boxMesh({-15, -3, 24}, {-9, 3, 30})));  // (4, 4) -> sqrt(32)
    expectPair(*w, cyl, side, 2.0, false);
    expectPair(*w, cyl, above, 3.0, false);
    expectPair(*w, cyl, corner, std::sqrt(32.0), false);
    auto p = queryPair(*w, cyl, side);
    CAM_ASSERT(p.has_value());
    CAM_EXPECT_NEAR(p->pointOnFirst.x, 5.0, kTol);
    CAM_EXPECT_NEAR(p->pointOnFirst.y, 0.0, kTol);
    CAM_EXPECT_NEAR(p->pointOnSecond.x, 7.0, kTol);

    auto w2 = make();
    const auto c2 = add(*w2, "cyl", meshGeom(cylinderMesh({0, 0, 0}, 5, 20)));
    const auto touch = add(*w2, "touch", meshGeom(boxMesh({5, -3, 5}, {15, 3, 10})));
    const auto top = add(*w2, "top", meshGeom(boxMesh({-3, -3, 20}, {3, 3, 30})));
    const auto pen = add(*w2, "pen", meshGeom(boxMesh({-15, -3, 5}, {-4, 3, 10})));
    expectPair(*w2, c2, touch, 0.0, false);
    expectPair(*w2, c2, top, 0.0, false);
    expectPair(*w2, c2, pen, 0.0, true);
  });

  testing::registerTest(p + "CylinderCylinder", [make] {
    auto w = make();
    const auto a = add(*w, "a", meshGeom(cylinderMesh({0, 0, 0}, 5, 20)));
    const auto sep = add(*w, "sep", meshGeom(cylinderMesh({14, 0, 0}, 4, 20)));
    const auto high = add(*w, "high", meshGeom(cylinderMesh({-14, 0, 25}, 4, 15)));  // (5, 5)
    expectPair(*w, a, sep, 5.0, false);
    expectPair(*w, a, high, std::sqrt(50.0), false);
    auto p = queryPair(*w, a, sep);
    CAM_ASSERT(p.has_value());
    CAM_EXPECT_NEAR(p->pointOnFirst.x, 5.0, kTol);
    CAM_EXPECT_NEAR(p->pointOnSecond.x, 10.0, kTol);

    auto w2 = make();
    const auto b = add(*w2, "b", meshGeom(cylinderMesh({0, 0, 0}, 5, 20)));
    const auto touch = add(*w2, "touch", meshGeom(cylinderMesh({9, 0, 0}, 4, 20)));
    const auto stacked = add(*w2, "stacked", meshGeom(cylinderMesh({0, 0, 20}, 2, 5)));
    const auto pen = add(*w2, "pen", meshGeom(cylinderMesh({-8, 0, 5}, 4, 10)));
    expectPair(*w2, b, touch, 0.0, false);
    expectPair(*w2, b, stacked, 0.0, false);
    expectPair(*w2, b, pen, 0.0, true);
  });

  testing::registerTest(p + "RevolvedToolVsBox", [make] {
    auto w = make();
    const auto tool = add(*w, "tool", revolvedGeom(toolProfile()));
    CAM_ASSERT(w->setPose(tool, Frame::translation({100, 50, 10})).ok());
    // World: cutter r3 z 10..35, shank r8 z 35..50, holder r20 z 50..90, axis at (100, 50).
    const auto nearHolder = add(*w, "nearHolder", meshGeom(boxMesh({122, 45, 60}, {130, 55, 70})));
    const auto nearCutter = add(*w, "nearCutter", meshGeom(boxMesh({80, 40, 0}, {95, 60, 30})));
    const auto below = add(*w, "below", meshGeom(boxMesh({95, 45, 0}, {105, 55, 9})));
    const auto diagonal = add(*w, "diagonal", meshGeom(boxMesh({116, 66, 60}, {130, 80, 70})));
    const auto pen = add(*w, "pen", meshGeom(boxMesh({60, 40, 70}, {81, 60, 75})));
    auto r = w->query(1e6);
    CAM_ASSERT(r.ok());
    auto check = [&](CollisionBodyId b, double expected) {
      auto pr = pair(r.value(), tool, b);
      CAM_ASSERT(pr.has_value());
      CAM_EXPECT(pr->distance <= expected + kTol);                       // conservative
      CAM_EXPECT(pr->distance >= expected - kRevolvedTolerance - kTol);  // and tight
      CAM_EXPECT(!pr->penetrating);
    };
    check(nearHolder, 2.0);
    check(nearCutter, 2.0);
    check(below, 1.0);
    check(diagonal, std::sqrt(2.0 * 16.0 * 16.0) - 20.0);
    auto pp = pair(r.value(), tool, pen);
    CAM_ASSERT(pp.has_value());
    CAM_EXPECT(pp->distance == 0.0);
    CAM_EXPECT(pp->penetrating);
    // Profile ordered from the top down describes the same solid.
    auto w2 = make();
    auto prof = toolProfile();
    std::vector<Vec2> rev(prof.rbegin(), prof.rend());
    const auto t2 = add(*w2, "tool", revolvedGeom(rev));
    const auto b2 = add(*w2, "box", meshGeom(boxMesh({22, -5, 50}, {30, 5, 60})));
    auto p2 = queryPair(*w2, t2, b2);
    CAM_ASSERT(p2.has_value());
    CAM_EXPECT(p2->distance <= 2.0 + kTol && p2->distance >= 2.0 - kRevolvedTolerance - kTol);
  });

  testing::registerTest(p + "GroupsAndIgnoreList", [make] {
    auto w = make();
    // Cutter and holder of one assembly touch (group 1); the spindle nose touches the holder and
    // is on the ignore list; a fixture touches the holder and must be reported.
    const auto cutter = add(*w, "cutter", meshGeom(cylinderMesh({0, 0, 0}, 3, 25)), 1);
    const auto holder = add(*w, "holder", meshGeom(cylinderMesh({0, 0, 25}, 20, 40)), 1);
    const auto nose = add(*w, "nose", meshGeom(boxMesh({-30, -30, 65}, {30, 30, 100})));
    const auto fixture = add(*w, "fixture", meshGeom(boxMesh({20, -10, 30}, {40, 10, 50})), 2);
    const auto clamp = add(*w, "clamp", meshGeom(boxMesh({40, -10, 30}, {50, 10, 50})), 2);
    CAM_ASSERT(w->ignorePair(nose, holder).ok());
    auto r = w->query(0.0);
    CAM_ASSERT(r.ok());
    CAM_EXPECT(!pair(r.value(), cutter, holder).has_value());   // same group
    CAM_EXPECT(!pair(r.value(), holder, nose).has_value());     // ignored
    CAM_EXPECT(!pair(r.value(), fixture, clamp).has_value());   // same group 2
    CAM_EXPECT(pair(r.value(), holder, fixture).has_value());   // reported
    CAM_EXPECT(r.value().size() == 1);
    // Group 0 is no group: two group-0 bodies report each other.
    const auto loose = add(*w, "loose", meshGeom(boxMesh({-30, -30, 100}, {30, 30, 110})));
    r = w->query(0.0);
    CAM_ASSERT(r.ok());
    CAM_EXPECT(pair(r.value(), nose, loose).has_value());
    // setGeometry keeps id, pose, group and ignore entries.
    CAM_ASSERT(w->setPose(holder, Frame::translation({0, 0, 1})).ok());
    CAM_ASSERT(w->setGeometry(holder, meshGeom(cylinderMesh({0, 0, 24}, 20, 40))).ok());
    r = w->query(0.0);
    CAM_ASSERT(r.ok());
    CAM_EXPECT(!pair(r.value(), holder, nose).has_value());
    CAM_EXPECT(!pair(r.value(), cutter, holder).has_value());
    auto hf = pair(r.value(), holder, fixture);
    CAM_EXPECT(hf.has_value() && hf->distance == 0.0);
    CAM_EXPECT(w->name(holder).ok() && w->name(holder).value() == "holder");
    CAM_EXPECT(!w->setGeometry(CollisionBodyId{42}, meshGeom(boxMesh({0, 0, 0}, {1, 1, 1}))).ok());
  });

  testing::registerTest(p + "ResultOrder", [make] {
    auto w = make();
    // Added in an order unrelated to position; every pair is within clearance 100.
    std::vector<CollisionBodyId> ids;
    const double xs[] = {30, 0, 20, 10};
    for (int i = 0; i < 4; ++i)
      ids.push_back(add(*w, "b" + std::to_string(i), meshGeom(boxMesh({xs[i], 0, 0}, {xs[i] + 5, 5, 5}))));
    auto r = w->query(100.0);
    CAM_ASSERT(r.ok());
    CAM_ASSERT(r.value().size() == 6);
    for (std::size_t i = 0; i < r.value().size(); ++i) {
      CAM_EXPECT(r.value()[i].first < r.value()[i].second);
      if (i > 0) {
        const auto& a = r.value()[i - 1];
        const auto& b = r.value()[i];
        CAM_EXPECT(a.first < b.first || (a.first == b.first && a.second < b.second));
      }
    }
    CAM_EXPECT(r.value()[0].first == ids[0] && r.value()[0].second == ids[1]);
    CAM_EXPECT_NEAR(r.value()[0].distance, 25.0, kTol);
    CAM_EXPECT(r.value()[5].first == ids[2] && r.value()[5].second == ids[3]);
    CAM_EXPECT_NEAR(r.value()[5].distance, 5.0, kTol);
  });

  testing::registerTest(p + "PosesMoveBodies", [make] {
    auto w = make();
    const auto a = add(*w, "a", meshGeom(boxMesh({0, 0, 0}, {10, 10, 10})));
    const auto b = add(*w, "b", meshGeom(boxMesh({0, 0, 0}, {10, 10, 10})));
    CAM_ASSERT(w->setPose(b, Frame::translation({0, 0, 17})).ok());
    expectPair(*w, a, b, 7.0, false);
    // Rotation is a valid pose (backends may support it): a 90-degree turn about z of a box
    // centred on the axis keeps the same solid.
    auto c = add(*w, "c", meshGeom(boxMesh({-5, -5, 30}, {5, 5, 40})));
    auto s = w->setPose(c, rotatedZ(kPi / 2));
    if (s.ok()) {
      expectPair(*w, b, c, 3.0, false);
    } else {
      CAM_EXPECT(s.error().code == ErrorCode::kUnsupported);
    }
  });

  testing::registerTest(p + "SweepFirstContact", [make] {
    auto w = make();
    const auto mover = add(*w, "mover", meshGeom(boxMesh({0, 0, 0}, {10, 10, 10})));
    const auto wall = add(*w, "wall", meshGeom(boxMesh({25, 0, 0}, {30, 10, 10})));
    (void)wall;
    auto check = [&](const Frame& from, const Frame& to, double clearance, double tTrue) {
      auto r = w->sweep(mover, from, to, clearance);
      CAM_ASSERT(r.ok());
      CAM_ASSERT(r.value().has_value());
      const auto& c = *r.value();
      CAM_EXPECT(c.t <= tTrue + 1e-12);
      CAM_EXPECT(c.t >= tTrue - 1e-6);
      CAM_EXPECT(c.t >= 0.0 && c.t <= 1.0);
      CAM_EXPECT(c.at.first == mover || c.at.second == mover);
      CAM_EXPECT_NEAR(c.at.distance, clearance, 1e-5);
    };
    check(Frame{}, Frame::translation({20, 0, 0}), 0.0, 0.75);
    check(Frame{}, Frame::translation({20, 0, 0}), 1.0, 0.70);
    check(Frame::translation({-30, 0, 0}), Frame::translation({70, 0, 0}), 0.5, 44.5 / 100.0);
    // No contact on the way.
    auto r = w->sweep(mover, Frame{}, Frame::translation({0, 0, 50}), 1.0);
    CAM_ASSERT(r.ok());
    CAM_EXPECT(!r.value().has_value());
    // Already within clearance at the start: t = 0.
    auto r0 = w->sweep(mover, Frame::translation({14, 0, 0}), Frame::translation({0, 0, 0}), 2.0);
    CAM_ASSERT(r0.ok());
    CAM_ASSERT(r0.value().has_value());
    CAM_EXPECT(r0.value()->t == 0.0);
    // The stored pose is unchanged.
    auto q = w->query(1e6);
    CAM_ASSERT(q.ok());
    CAM_EXPECT_NEAR(q.value()[0].distance, 15.0, kTol);
  });

  testing::registerTest(p + "SweepNearMissAndDiagonal", [make] {
    auto w = make();
    const auto mover = add(*w, "mover", meshGeom(boxMesh({0, 0, 0}, {10, 10, 10})));
    add(*w, "rail", meshGeom(boxMesh({0, 11.5, 0}, {10, 20, 10})));
    // Passes the rail at a constant 1.5 mm gap.
    const Frame from = Frame::translation({-50, 0, 0}), to = Frame::translation({50, 0, 0});
    auto miss = w->sweep(mover, from, to, 1.0);
    CAM_ASSERT(miss.ok());
    CAM_EXPECT(!miss.value().has_value());
    auto hit = w->sweep(mover, from, to, 2.0);
    CAM_ASSERT(hit.ok());
    CAM_ASSERT(hit.value().has_value());
    const double tTrue = (40.0 - std::sqrt(4.0 - 2.25)) / 100.0;
    CAM_EXPECT(hit.value()->t <= tTrue + 1e-12);
    CAM_EXPECT(hit.value()->t >= tTrue - 1e-6);

    // Cylinder moving diagonally down onto a block: first contact needs both x and z overlap.
    auto w2 = make();
    const auto cyl = add(*w2, "cyl", meshGeom(cylinderMesh({0, 0, 0}, 5, 20)));
    add(*w2, "block", meshGeom(boxMesh({10, -10, -50}, {40, 10, -10})));
    auto d = w2->sweep(cyl, Frame{}, Frame::translation({30, 0, -30}), 0.0);
    CAM_ASSERT(d.ok());
    CAM_ASSERT(d.value().has_value());
    CAM_EXPECT(d.value()->t <= 1.0 / 3.0 + 1e-12);
    CAM_EXPECT(d.value()->t >= 1.0 / 3.0 - 1e-6);
  });

  testing::registerTest(p + "SweepFaceThroughSmallBody", [make] {
    // A large plate rises through a small block in its middle: no vertex or edge of the plate
    // ever touches the block, only the inside of its top face does.
    auto w = make();
    const auto plate = add(*w, "plate", meshGeom(boxMesh({0, 0, 0}, {100, 100, 10})));
    add(*w, "block", meshGeom(boxMesh({49, 49, 30}, {51, 51, 31})));
    auto r = w->sweep(plate, Frame{}, Frame::translation({0, 0, 50}), 0.0);
    CAM_ASSERT(r.ok());
    CAM_ASSERT(r.value().has_value());
    CAM_EXPECT(r.value()->t <= 0.4 + 1e-12);
    CAM_EXPECT(r.value()->t >= 0.4 - 1e-6);
    // Ends with the block fully inside the plate: still found.
    auto inside = w->sweep(plate, Frame{}, Frame::translation({0, 0, 25.5}), 0.0);
    CAM_ASSERT(inside.ok());
    CAM_ASSERT(inside.value().has_value());
    CAM_EXPECT(inside.value()->t <= 20.0 / 25.5 + 1e-12 && inside.value()->t >= 20.0 / 25.5 - 1e-6);
  });

  testing::registerTest(p + "SweepFirstOfSeveralAndFilters", [make] {
    auto w = make();
    const auto tool = add(*w, "tool", meshGeom(cylinderMesh({0, 0, 0}, 5, 20)), 1);
    add(*w, "holder", meshGeom(cylinderMesh({0, 0, 20}, 10, 20)), 1);  // same group: never reported
    const auto far = add(*w, "far", meshGeom(boxMesh({60, -5, 0}, {70, 5, 10})));
    const auto nearB = add(*w, "near", meshGeom(boxMesh({30, -5, 0}, {40, 5, 10})));
    const auto ignored = add(*w, "ignored", meshGeom(boxMesh({10, -5, 0}, {20, 5, 10})));
    CAM_ASSERT(w->ignorePair(tool, ignored).ok());
    auto r = w->sweep(tool, Frame{}, Frame::translation({100, 0, 0}), 0.0);
    CAM_ASSERT(r.ok());
    CAM_ASSERT(r.value().has_value());
    CAM_EXPECT(r.value()->t <= 0.25 + 1e-12 && r.value()->t >= 0.25 - 1e-6);
    CAM_EXPECT(r.value()->at.first == tool && r.value()->at.second == nearB);
    (void)far;
  });

  testing::registerTest(p + "SweepRejectsRotation", [make] {
    auto w = make();
    const auto a = add(*w, "a", meshGeom(boxMesh({0, 0, 0}, {10, 10, 10})));
    add(*w, "b", meshGeom(boxMesh({50, 0, 0}, {60, 10, 10})));
    auto r = w->sweep(a, Frame{}, rotatedZ(kPi / 2, {10, 0, 0}), 0.0);
    CAM_EXPECT(!r.ok() && r.error().code == ErrorCode::kInvalidArgument);
    r = w->sweep(a, Frame{}, rotatedZ(1e-9, {10, 0, 0}), 0.0);
    CAM_EXPECT(!r.ok() && r.error().code == ErrorCode::kInvalidArgument);
    r = w->sweep(CollisionBodyId{99}, Frame{}, Frame::translation({1, 0, 0}), 0.0);
    CAM_EXPECT(!r.ok());
    r = w->sweep(a, Frame{}, Frame::translation({1, 0, 0}), -1.0);
    CAM_EXPECT(!r.ok() && r.error().code == ErrorCode::kInvalidArgument);
  });

  testing::registerTest(p + "Repeatable", [make] {
    auto build = [&make] {
      auto w = make();
      add(*w, "a", meshGeom(cylinderMesh({0, 0, 0}, 5, 20)));
      add(*w, "b", meshGeom(boxMesh({7, -3, 5}, {15, 3, 10})));
      add(*w, "c", revolvedGeom(toolProfile()));
      add(*w, "d", meshGeom(boxMesh({-40, -40, -10}, {40, 40, 0})));
      (void)w->setPose(CollisionBodyId{3}, Frame::translation({30, 30, 1}));
      return w;
    };
    auto w1 = build();
    auto w2 = build();
    auto q1 = w1->query(50.0), q1b = w1->query(50.0), q2 = w2->query(50.0);
    CAM_ASSERT(q1.ok() && q1b.ok() && q2.ok());
    CAM_ASSERT(q1.value().size() == q2.value().size() && q1.value().size() == q1b.value().size());
    CAM_EXPECT(!q1.value().empty());
    for (std::size_t i = 0; i < q1.value().size(); ++i) {
      CAM_EXPECT(sameProximity(q1.value()[i], q2.value()[i]));
      CAM_EXPECT(sameProximity(q1.value()[i], q1b.value()[i]));
    }
    auto s1 = w1->sweep(CollisionBodyId{3}, Frame::translation({30, 30, 1}), Frame::translation({-30, 0, 1}), 0.5);
    auto s2 = w2->sweep(CollisionBodyId{3}, Frame::translation({30, 30, 1}), Frame::translation({-30, 0, 1}), 0.5);
    CAM_ASSERT(s1.ok() && s2.ok());
    CAM_ASSERT(s1.value().has_value() == s2.value().has_value());
    if (s1.value()) {
      CAM_EXPECT(s1.value()->t == s2.value()->t);
      CAM_EXPECT(sameProximity(s1.value()->at, s2.value()->at));
    }
  });
}

}  // namespace cam::conformance
