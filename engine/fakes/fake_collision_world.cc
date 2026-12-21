// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
#include "engine/fakes/fake_collision_world.h"

#include <algorithm>
#include <cmath>
#include <limits>

namespace cam::fakes {
namespace {

constexpr double kEps = 1e-12;       // penetration depth below this counts as touching
constexpr double kRecogTol = 1e-9;   // mesh recognition tolerance (relative to size)

using Part = FakeCollisionWorld::Part;

struct PartDistance {
  double d = 0;
  bool penetrating = false;
  Vec3 pa, pb;
};

// Closest points of intervals [a0, a1] and [b0, b1].
struct Interval1 {
  double gap = 0, pa = 0, pb = 0;
  bool interiorOverlap = false;
};
Interval1 interval(double a0, double a1, double b0, double b1) {
  Interval1 r;
  if (a1 < b0) {
    r.gap = b0 - a1, r.pa = a1, r.pb = b0;
  } else if (b1 < a0) {
    r.gap = a0 - b1, r.pa = a0, r.pb = b1;
  } else {
    const double lo = std::max(a0, b0), hi = std::min(a1, b1);
    r.pa = r.pb = 0.5 * (lo + hi);
    r.interiorOverlap = hi - lo > kEps;
  }
  return r;
}

// 2D cross-sections of boxes (rectangles) and cylinders (disks).
struct Shape2 {
  bool disk = false;
  Vec2 lo, hi;   // rectangle
  Vec2 c;        // disk centre
  double r = 0;
};
struct Dist2 {
  double d = 0;
  bool penetrating = false;
  Vec2 pa, pb;
};

Vec2 clampTo(Vec2 p, Vec2 lo, Vec2 hi) { return {std::clamp(p.x, lo.x, hi.x), std::clamp(p.y, lo.y, hi.y)}; }

Dist2 diskRect(const Shape2& disk, const Shape2& rect) {
  Dist2 r;
  const Vec2 q = clampTo(disk.c, rect.lo, rect.hi);
  const double l = distance(q, disk.c);
  if (l > disk.r) {
    r.d = l - disk.r;
    r.pa = disk.c + (q - disk.c) * (disk.r / l);
    r.pb = q;
  } else {
    r.pa = r.pb = q;
    r.penetrating = disk.r - l > kEps;
  }
  return r;
}

Dist2 dist2(const Shape2& a, const Shape2& b) {
  if (!a.disk && !b.disk) {
    const auto x = interval(a.lo.x, a.hi.x, b.lo.x, b.hi.x);
    const auto y = interval(a.lo.y, a.hi.y, b.lo.y, b.hi.y);
    return {std::hypot(x.gap, y.gap), x.interiorOverlap && y.interiorOverlap, {x.pa, y.pa}, {x.pb, y.pb}};
  }
  if (a.disk && !b.disk) return diskRect(a, b);
  if (!a.disk && b.disk) {
    Dist2 r = diskRect(b, a);
    std::swap(r.pa, r.pb);
    return r;
  }
  Dist2 r;
  const Vec2 v = b.c - a.c;
  const double l = norm(v);
  const Vec2 u = l > 0 ? v / l : Vec2{1, 0};
  if (l > a.r + b.r) {
    r.d = l - a.r - b.r;
    r.pa = a.c + u * a.r;
    r.pb = b.c - u * b.r;
  } else {
    r.penetrating = a.r + b.r - l > kEps;
    r.pa = r.pb = a.c + u * std::min(a.r, 0.5 * (l + a.r - b.r));
  }
  return r;
}

Shape2 section(const Part& p) {
  Shape2 s;
  if (p.kind == Part::Kind::kBox) {
    s.lo = xy(p.lo), s.hi = xy(p.hi);
  } else {
    s.disk = true, s.c = xy(p.lo), s.r = p.radius;
  }
  return s;
}

// Closest point of a box or cylinder to a point.
Vec3 closestOnPrism(const Part& p, Vec3 q) {
  Vec2 c2;
  if (p.kind == Part::Kind::kBox) {
    c2 = clampTo(xy(q), xy(p.lo), xy(p.hi));
  } else {
    const Vec2 v = xy(q) - xy(p.lo);
    const double l = norm(v);
    c2 = l > p.radius ? xy(p.lo) + v * (p.radius / l) : xy(q);
  }
  return {c2.x, c2.y, std::clamp(q.z, p.lo.z, p.hi.z)};
}

PartDistance sphereVs(const Part& s, const Part& other) {
  PartDistance r;
  const Vec3 c = s.lo;
  Vec3 q;
  double reach = s.radius;
  if (other.kind == Part::Kind::kSphere) {
    const Vec3 v = other.lo - c;
    const double l = norm(v);
    q = l > other.radius ? other.lo - v * (other.radius / l) : c;
  } else {
    q = closestOnPrism(other, c);
  }
  const double l = distance(q, c);
  if (l > reach) {
    r.d = l - reach;
    r.pa = c + (q - c) * (reach / l);
    r.pb = q;
  } else {
    r.pa = r.pb = q;
    // Inside the other solid (l == 0 for a prism) or overlapping by more than kEps.
    r.penetrating = reach - l > kEps || (other.kind != Part::Kind::kSphere && l == 0.0);
  }
  return r;
}

PartDistance partDistance(const Part& a, const Part& b) {
  if (a.kind == Part::Kind::kSphere) return sphereVs(a, b);
  if (b.kind == Part::Kind::kSphere) {
    PartDistance r = sphereVs(b, a);
    std::swap(r.pa, r.pb);
    return r;
  }
  const Dist2 s = dist2(section(a), section(b));
  const auto z = interval(a.lo.z, a.hi.z, b.lo.z, b.hi.z);
  PartDistance r;
  r.d = std::hypot(s.d, z.gap);
  r.penetrating = s.penetrating && z.interiorOverlap;
  r.pa = {s.pa.x, s.pa.y, z.pa};
  r.pb = {s.pb.x, s.pb.y, z.pb};
  return r;
}

Part moved(Part p, Vec3 offset) {
  p.lo = p.lo + offset;
  p.hi = p.hi + offset;
  return p;
}

bool finite(Vec3 v) { return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z); }

bool sameAxes(const Frame& a, const Frame& b, double tol) {
  auto close = [tol](Vec3 u, Vec3 v) {
    return std::fabs(u.x - v.x) <= tol && std::fabs(u.y - v.y) <= tol && std::fabs(u.z - v.z) <= tol;
  };
  return close(a.x, b.x) && close(a.y, b.y) && close(a.z, b.z);
}

bool validFrame(const Frame& f) {
  return finite(f.origin) && finite(f.x) && finite(f.y) && finite(f.z) && f.isValid();
}

bool validClearance(double c) { return std::isfinite(c) && c >= 0.0; }

Result<std::vector<Part>> recogniseMesh(const Mesh& m) {
  if (m.indices.empty() || !isStructurallyValid(m))
    return makeError(ErrorCode::kInvalidArgument, "mesh is empty or structurally invalid");
  std::vector<Vec3> v = m.vertices;
  for (const auto& p : v)
    if (!finite(p)) return makeError(ErrorCode::kInvalidArgument, "mesh has a non-finite vertex");
  auto less = [](Vec3 a, Vec3 b) {
    if (a.x != b.x) return a.x < b.x;
    if (a.y != b.y) return a.y < b.y;
    return a.z < b.z;
  };
  std::sort(v.begin(), v.end(), less);
  v.erase(std::unique(v.begin(), v.end()), v.end());
  const Box3 b = bounds(m);
  const double scale = std::max({1.0, b.max.x - b.min.x, b.max.y - b.min.y, b.max.z - b.min.z});
  const double tol = kRecogTol * scale;

  // Box: the 8 corners of its bounds.
  if (v.size() == 8) {
    bool corners = b.max.x > b.min.x && b.max.y > b.min.y && b.max.z > b.min.z;
    for (const auto& p : v)
      corners = corners && (p.x == b.min.x || p.x == b.max.x) && (p.y == b.min.y || p.y == b.max.y) &&
                (p.z == b.min.z || p.z == b.max.z);
    if (corners) return std::vector<Part>{Part{Part::Kind::kBox, b.min, b.max, 0}};
  }
  Vec3 centre{};
  for (const auto& p : v) centre = centre + p;
  centre = centre / static_cast<double>(v.size());

  // Cylinder along z.
  {
    bool ok = b.max.z - b.min.z > tol;
    double radius = 0;
    for (const auto& p : v) radius = std::max(radius, norm(xy(p) - xy(centre)));
    int rimLow = 0, rimHigh = 0;
    for (const auto& p : v) {
      const bool low = std::fabs(p.z - b.min.z) <= tol, high = std::fabs(p.z - b.max.z) <= tol;
      const double r = norm(xy(p) - xy(centre));
      const bool onAxis = r <= tol, onRim = std::fabs(r - radius) <= tol;
      ok = ok && (low || high) && (onAxis || onRim);
      if (onRim && low) ++rimLow;
      if (onRim && high) ++rimHigh;
    }
    if (ok && radius > tol && rimLow >= 8 && rimHigh >= 8)
      return std::vector<Part>{Part{Part::Kind::kCylinder, {centre.x, centre.y, b.min.z},
                                    {centre.x, centre.y, b.max.z}, radius}};
  }
  // Sphere.
  if (v.size() >= 12) {
    double radius = 0;
    for (const auto& p : v) radius = std::max(radius, distance(p, centre));
    bool ok = radius > tol;
    for (const auto& p : v) ok = ok && std::fabs(distance(p, centre) - radius) <= tol;
    if (ok) return std::vector<Part>{Part{Part::Kind::kSphere, centre, centre, radius}};
  }
  return makeError(ErrorCode::kUnsupported,
                   "FakeCollisionWorld supports only axis-aligned boxes, z-axis cylinders and spheres");
}

Result<std::vector<Part>> recogniseProfile(const std::vector<Vec2>& profile) {
  if (profile.size() < 2) return makeError(ErrorCode::kInvalidArgument, "revolved profile needs 2 points");
  for (const auto& p : profile)
    if (!std::isfinite(p.x) || !std::isfinite(p.y) || p.x < 0.0)
      return makeError(ErrorCode::kInvalidArgument, "revolved profile point with radius < 0 or not finite");
  std::vector<Vec2> pts;
  if (profile.front().x > 0) pts.push_back({0, profile.front().y});
  pts.insert(pts.end(), profile.begin(), profile.end());
  if (profile.back().x > 0) pts.push_back({0, profile.back().y});
  std::vector<Part> parts;
  int zSign = 0;
  for (std::size_t i = 0; i + 1 < pts.size(); ++i) {
    const Vec2 a = pts[i], c = pts[i + 1];
    if (a == c) continue;
    if (a.x != c.x && a.y != c.y)
      return makeError(ErrorCode::kUnsupported, "FakeCollisionWorld supports only stepped profiles");
    if (a.y != c.y) {
      const int s = c.y > a.y ? 1 : -1;
      if (zSign != 0 && s != zSign)
        return makeError(ErrorCode::kUnsupported, "FakeCollisionWorld needs profiles monotone in z");
      zSign = s;
      if (a.x > 0)
        parts.push_back(Part{Part::Kind::kCylinder, {0, 0, std::min(a.y, c.y)}, {0, 0, std::max(a.y, c.y)}, a.x});
    }
  }
  if (parts.empty()) return makeError(ErrorCode::kInvalidArgument, "revolved profile encloses no volume");
  return parts;
}

}  // namespace

Result<std::vector<Part>> FakeCollisionWorld::recognise(const CollisionGeometry& g) {
  if (g.kind == CollisionGeometry::Kind::kRevolved) return recogniseProfile(g.profile);
  return recogniseMesh(g.mesh);
}

const FakeCollisionWorld::Body* FakeCollisionWorld::find(CollisionBodyId id) const {
  if (!id.valid() || id.value > bodies_.size()) return nullptr;
  return &bodies_[id.value - 1];
}

bool FakeCollisionWorld::filtered(CollisionBodyId a, CollisionBodyId b) const {
  const Body& ba = bodies_[a.value - 1];
  const Body& bb = bodies_[b.value - 1];
  if (ba.group != 0 && ba.group == bb.group) return true;
  return ignored_.count({std::min(a.value, b.value), std::max(a.value, b.value)}) > 0;
}

Result<CollisionBodyId> FakeCollisionWorld::addBody(const std::string& name, const CollisionGeometry& geometry,
                                                    int group) {
  if (name.empty()) return makeError(ErrorCode::kInvalidArgument, "body name is empty");
  for (const auto& b : bodies_)
    if (b.name == name) return makeError(ErrorCode::kInvalidArgument, "duplicate body name: " + name);
  auto parts = recognise(geometry);
  if (!parts.ok()) return parts.error();
  bodies_.push_back(Body{name, group, Vec3{}, std::move(parts).value()});
  return CollisionBodyId{bodies_.size()};
}

Status FakeCollisionWorld::setGeometry(CollisionBodyId body, const CollisionGeometry& geometry) {
  if (!find(body)) return makeError(ErrorCode::kNotFound, "no such body");
  auto parts = recognise(geometry);
  if (!parts.ok()) return parts.error();
  bodies_[body.value - 1].parts = std::move(parts).value();
  return Status::Ok();
}

Status FakeCollisionWorld::setPose(CollisionBodyId body, const Frame& pose) {
  if (!find(body)) return makeError(ErrorCode::kNotFound, "no such body");
  if (!validFrame(pose)) return makeError(ErrorCode::kInvalidArgument, "pose is not an orthonormal right-handed frame");
  if (!sameAxes(pose, Frame{}, 1e-12))
    return makeError(ErrorCode::kUnsupported, "FakeCollisionWorld supports translation-only poses");
  bodies_[body.value - 1].offset = pose.origin;
  return Status::Ok();
}

Status FakeCollisionWorld::ignorePair(CollisionBodyId a, CollisionBodyId b) {
  if (!find(a) || !find(b)) return makeError(ErrorCode::kNotFound, "no such body");
  if (a == b) return makeError(ErrorCode::kInvalidArgument, "a body cannot be paired with itself");
  ignored_.insert({std::min(a.value, b.value), std::max(a.value, b.value)});
  return Status::Ok();
}

Result<std::string> FakeCollisionWorld::name(CollisionBodyId body) const {
  const Body* b = find(body);
  if (!b) return makeError(ErrorCode::kNotFound, "no such body");
  return b->name;
}

Proximity FakeCollisionWorld::proximity(CollisionBodyId a, Vec3 offsetA, CollisionBodyId b, Vec3 offsetB) const {
  if (b < a) {
    std::swap(a, b);
    std::swap(offsetA, offsetB);
  }
  const Body& ba = bodies_[a.value - 1];
  const Body& bb = bodies_[b.value - 1];
  Proximity best;
  best.first = a;
  best.second = b;
  best.distance = std::numeric_limits<double>::infinity();
  bool penetrating = false;
  for (const auto& pa : ba.parts)
    for (const auto& pb : bb.parts) {
      const PartDistance d = partDistance(moved(pa, offsetA), moved(pb, offsetB));
      penetrating = penetrating || d.penetrating;
      if (d.d < best.distance) {
        best.distance = d.d;
        best.pointOnFirst = d.pa;
        best.pointOnSecond = d.pb;
      }
    }
  best.distance = std::max(0.0, best.distance);
  best.penetrating = penetrating;
  return best;
}

Result<std::vector<Proximity>> FakeCollisionWorld::query(double clearance) const {
  if (!validClearance(clearance)) return makeError(ErrorCode::kInvalidArgument, "clearance must be finite and >= 0");
  std::vector<Proximity> out;
  for (std::uint64_t i = 1; i <= bodies_.size(); ++i)
    for (std::uint64_t j = i + 1; j <= bodies_.size(); ++j) {
      const CollisionBodyId a{i}, b{j};
      if (filtered(a, b)) continue;
      Proximity p = proximity(a, bodies_[i - 1].offset, b, bodies_[j - 1].offset);
      if (p.distance <= clearance) out.push_back(p);
    }
  return out;
}

Result<std::optional<SweepContact>> FakeCollisionWorld::sweep(CollisionBodyId moving, const Frame& from,
                                                              const Frame& to, double clearance) const {
  if (!find(moving)) return makeError(ErrorCode::kNotFound, "no such body");
  if (!validClearance(clearance)) return makeError(ErrorCode::kInvalidArgument, "clearance must be finite and >= 0");
  if (!validFrame(from) || !validFrame(to))
    return makeError(ErrorCode::kInvalidArgument, "sweep frames must be orthonormal and right-handed");
  if (!sameAxes(from, to, 1e-12))
    return makeError(ErrorCode::kInvalidArgument, "sweep must be a pure translation (axes differ)");
  if (!sameAxes(from, Frame{}, 1e-12))
    return makeError(ErrorCode::kUnsupported, "FakeCollisionWorld supports translation-only poses");

  const Vec3 o0 = from.origin, delta = to.origin - from.origin;
  auto offsetAt = [&](double t) { return o0 + delta * t; };
  const double limit = clearance + kEps;
  const Body& mb = bodies_[moving.value - 1];

  std::optional<double> bestT;
  CollisionBodyId bestOther;
  for (std::uint64_t j = 1; j <= bodies_.size(); ++j) {
    const CollisionBodyId other{j};
    if (other == moving || filtered(moving, other)) continue;
    const Body& ob = bodies_[j - 1];
    for (const auto& pm : mb.parts)
      for (const auto& po : ob.parts) {
        const Part fixed = moved(po, ob.offset);
        // Distance along a translation is convex in t for convex parts.
        auto f = [&](double t) { return partDistance(moved(pm, offsetAt(t)), fixed).d; };
        double t = 0.0;
        if (f(0.0) > limit) {
          // Golden-section search for the minimum on [0, 1].
          constexpr double kG = 0.6180339887498949;
          double a = 0.0, b = 1.0, x1 = b - kG * (b - a), x2 = a + kG * (b - a);
          double f1 = f(x1), f2 = f(x2);
          for (int it = 0; it < 200 && b - a > 1e-15; ++it) {
            if (f1 <= f2) {
              b = x2, x2 = x1, f2 = f1, x1 = b - kG * (b - a), f1 = f(x1);
            } else {
              a = x1, x1 = x2, f1 = f2, x2 = a + kG * (b - a), f2 = f(x2);
            }
          }
          double hi = f1 <= f2 ? x1 : x2;
          if (f(hi) > limit) {
            if (f(1.0) > limit) continue;  // never within clearance
            hi = 1.0;
          }
          // Bisection: f(lo) > limit, f(hi) <= limit; the first crossing is in (lo, hi].
          double lo = 0.0;
          for (int it = 0; it < 200 && hi - lo > 1e-13; ++it) {
            const double mid = 0.5 * (lo + hi);
            (f(mid) <= limit ? hi : lo) = mid;
          }
          t = lo;
        }
        if (!bestT || t < *bestT) {
          bestT = t;
          bestOther = other;
        }
      }
  }
  if (!bestT) return std::optional<SweepContact>{};
  SweepContact c;
  c.t = *bestT;
  c.at = proximity(moving, offsetAt(c.t), bestOther, bodies_[bestOther.value - 1].offset);
  return std::optional<SweepContact>{c};
}

}  // namespace cam::fakes
