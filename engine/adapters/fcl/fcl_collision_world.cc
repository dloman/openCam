// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
//
// FCL-backed CollisionWorld. See the header for the contract details. Proof of the sweep
// guarantee, for review:
//
//   Notation: A moves by translation, A(s) = A(0) + s v; B is fixed; c > 0 the clearance
//   raised to at least kContactEps (the static query's contact tolerance; see clean());
//   d(s) the distance between the solids A(s) and B. S = union of A(s), s in [ta, tb] (the
//   swept solid); soup = surface of A(ta), surface of A(tb), and every edge of A swept over
//   [ta, tb] (parallelograms). clean(ta, tb) := dist(soup, surface of B) > c and no connected
//   component of B has a vertex in S.
//
//   (1) Boundary of S is contained in the soup. A boundary point x of S lies on the surface of
//       some A(s). If s is interior to [ta, tb] and x is interior to a face F not parallel to
//       v, A(s +- eps) covers a neighbourhood of x, so x is interior to S. If F is parallel to
//       v, follow x - u v inside F until it reaches an edge of F (x is on that edge's sweep) or
//       u reaches ta / tb (x is on A(ta) or A(tb)). Points on edges or vertices of A(s) are on
//       edge sweeps.
//   (2) Soundness: every soup point is on the surface of some A(s), s in [ta, tb], and a
//       vertex of B in S is in some A(s). So "not clean" implies some s in [ta, tb] with
//       d(s) <= c.
//   (3) Completeness, assuming d(ta) > c (so A(ta) and B are disjoint): suppose d(s*) <= c for
//       some s* in [ta, tb].
//       - If B and S are disjoint, dist(B, S) <= d(s*) <= c is attained on the boundary of S,
//         which is in the soup (1), and on the surface of B: not clean.
//       - Otherwise take a component of B that meets S. If it does not meet the boundary of S
//         it lies inside S, so its vertex is in S: not clean. If it meets the boundary of S at
//         x, x is on a soup triangle. Faces of A(ta) are disjoint from B. A face of A(tb)
//         inside B has edges whose sweeps start outside B (at ta) and end inside: they cross
//         the surface of B. An edge sweep starts outside B, so if it reaches into B it crosses
//         the surface of B. Either way the soup touches the surface of B: distance 0, not clean.
//   (4) The search: the static check at t = 0 is clean (else t = 0 is reported). Bisection
//       keeps [0, lo] covered by clean intervals and [lo, hi] not clean. By (3) every s in
//       [0, lo] has d(s) > c; by (2) some s in [lo, hi] has d(s) <= c. So the true first contact
//       t* satisfies lo < t* <= hi, and lo is reported when hi - lo <= kFclSweepTolerance.
//
//   The geometric predicates (FCL triangle distance, winding number, segment-triangle test)
//   are evaluated in double precision; the segment test is inclusive by 1e-12 (relative), so
//   rounding can only add contacts, never remove them.
#include "engine/adapters/fcl/fcl_collision_world.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <exception>
#include <limits>
#include <map>
#include <memory>
#include <numeric>
#include <set>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "engine/types/box.h"
#include "engine/types/frame.h"
#include "engine/types/units.h"
#include "fcl/geometry/bvh/BVH_model.h"
#include "fcl/math/bv/OBBRSS.h"
#include "fcl/narrowphase/collision.h"
#include "fcl/narrowphase/detail/primitive_shape_algorithm/triangle_distance.h"
#include "fcl/narrowphase/collision_object.h"
#include "fcl/narrowphase/collision_request.h"
#include "fcl/narrowphase/collision_result.h"
#include "fcl/narrowphase/distance.h"
#include "fcl/narrowphase/distance_request.h"
#include "fcl/narrowphase/distance_result.h"

namespace cam::adapters {
namespace {

using Model = ::fcl::BVHModel<::fcl::OBBRSSd>;
using Tri = std::array<std::uint32_t, 3>;

constexpr double kContactEps = 1e-9;   // distances at or below this are contact (reported as 0)
constexpr double kGeomEps = 1e-9;      // geometric tolerance for the penetration tests, mm
constexpr std::size_t kMaxProbes = 64; // vertices per body tested for strict containment
constexpr std::size_t kMaxContacts = 100000;

// ---------------------------------------------------------------------------------------------
// Prepared geometry (no FCL)

struct Prepared {
  std::vector<Vec3> v;
  std::vector<Tri> t;
  std::vector<std::pair<std::uint32_t, std::uint32_t>> edges;  // undirected, a < b, sorted
  std::vector<std::uint32_t> componentVertex;                  // one vertex per connected component
  Box3 box;
};

bool finite(Vec3 p) { return std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z); }

struct VecLess {
  bool operator()(const Vec3& a, const Vec3& b) const {
    if (a.x != b.x) return a.x < b.x;
    if (a.y != b.y) return a.y < b.y;
    return a.z < b.z;
  }
};

double tripleProduct(Vec3 a, Vec3 b, Vec3 c) { return dot(a, cross(b, c)); }

Result<Prepared> prepare(const Mesh& m) {
  if (m.indices.empty() || m.indices.size() % 3 != 0)
    return makeError(ErrorCode::kInvalidArgument, "mesh has no triangles or a partial triangle");
  for (auto i : m.indices)
    if (i >= m.vertices.size()) return makeError(ErrorCode::kInvalidArgument, "mesh index out of range");
  for (const auto& p : m.vertices)
    if (!finite(p)) return makeError(ErrorCode::kInvalidArgument, "mesh has a non-finite vertex");
  Prepared out;
  // Weld exact duplicates; new indices in order of first use.
  std::map<Vec3, std::uint32_t, VecLess> index;
  std::vector<std::uint32_t> remap(m.vertices.size());
  for (std::size_t i = 0; i < m.vertices.size(); ++i) {
    auto [it, inserted] = index.emplace(m.vertices[i], static_cast<std::uint32_t>(out.v.size()));
    if (inserted) out.v.push_back(m.vertices[i]);
    remap[i] = it->second;
  }
  for (std::size_t k = 0; k < m.indices.size(); k += 3) {
    const Tri t{remap[m.indices[k]], remap[m.indices[k + 1]], remap[m.indices[k + 2]]};
    if (t[0] == t[1] || t[1] == t[2] || t[0] == t[2]) continue;  // degenerate after welding
    out.t.push_back(t);
  }
  if (out.t.empty()) return makeError(ErrorCode::kInvalidArgument, "mesh has only degenerate triangles");
  // Closed and consistently oriented: each directed edge exactly once, its reverse exactly once.
  std::map<std::pair<std::uint32_t, std::uint32_t>, int> directed;
  for (const auto& t : out.t)
    for (int e = 0; e < 3; ++e) ++directed[{t[e], t[(e + 1) % 3]}];
  for (const auto& [e, n] : directed) {
    auto rev = directed.find({e.second, e.first});
    if (n != 1 || rev == directed.end() || rev->second != 1)
      return makeError(ErrorCode::kInvalidArgument,
                       "mesh is not closed and consistently oriented (each edge must be used once in each direction)");
    if (e.first < e.second) out.edges.push_back(e);
  }
  double volume6 = 0;
  for (const auto& t : out.t) volume6 += tripleProduct(out.v[t[0]], out.v[t[1]], out.v[t[2]]);
  if (!(volume6 > 0)) return makeError(ErrorCode::kInvalidArgument, "mesh is not outward-oriented (volume <= 0)");
  // Connected components (union-find), one representative vertex each, in index order.
  std::vector<std::uint32_t> parent(out.v.size());
  std::iota(parent.begin(), parent.end(), 0u);
  auto root = [&parent](std::uint32_t x) {
    while (parent[x] != x) x = parent[x] = parent[parent[x]];
    return x;
  };
  for (const auto& t : out.t) {
    const auto a = root(t[0]), b = root(t[1]), c = root(t[2]);
    parent[std::max(a, b)] = std::min(a, b);
    const auto ab = root(t[0]);
    parent[std::max(ab, c)] = std::min(ab, c);
  }
  std::set<std::uint32_t> seen;
  for (const auto& t : out.t)
    if (seen.insert(root(t[0])).second) out.componentVertex.push_back(t[0]);
  std::sort(out.componentVertex.begin(), out.componentVertex.end());
  out.box = Box3{out.v[0], out.v[0]};
  for (const auto& p : out.v) {
    out.box.min = {std::min(out.box.min.x, p.x), std::min(out.box.min.y, p.y), std::min(out.box.min.z, p.z)};
    out.box.max = {std::max(out.box.max.x, p.x), std::max(out.box.max.y, p.y), std::max(out.box.max.z, p.z)};
  }
  return out;
}

// Generalised winding number of a closed mesh at p (1 inside, 0 outside), Van Oosterom and
// Strackee's solid angle formula.
double winding(const Prepared& m, Vec3 p) {
  double sum = 0;
  for (const auto& t : m.t) {
    const Vec3 a = m.v[t[0]] - p, b = m.v[t[1]] - p, c = m.v[t[2]] - p;
    const double la = norm(a), lb = norm(b), lc = norm(c);
    const double num = tripleProduct(a, b, c);
    const double den = la * lb * lc + dot(a, b) * lc + dot(b, c) * la + dot(c, a) * lb;
    sum += 2.0 * std::atan2(num, den);
  }
  return sum / (4.0 * kPi);
}

bool inside(const Prepared& m, Vec3 p) { return winding(m, p) > 0.5; }

// Closest point on triangle abc to p (Ericson, Real-Time Collision Detection 5.1.5).
Vec3 closestOnTriangle(Vec3 p, Vec3 a, Vec3 b, Vec3 c) {
  const Vec3 ab = b - a, ac = c - a, ap = p - a;
  const double d1 = dot(ab, ap), d2 = dot(ac, ap);
  if (d1 <= 0 && d2 <= 0) return a;
  const Vec3 bp = p - b;
  const double d3 = dot(ab, bp), d4 = dot(ac, bp);
  if (d3 >= 0 && d4 <= d3) return b;
  const double vc = d1 * d4 - d3 * d2;
  if (vc <= 0 && d1 >= 0 && d3 <= 0) return a + ab * (d1 / (d1 - d3));
  const Vec3 cp = p - c;
  const double d5 = dot(ab, cp), d6 = dot(ac, cp);
  if (d6 >= 0 && d5 <= d6) return c;
  const double vb = d5 * d2 - d1 * d6;
  if (vb <= 0 && d2 >= 0 && d6 <= 0) return a + ac * (d2 / (d2 - d6));
  const double va = d3 * d6 - d5 * d4;
  if (va <= 0 && (d4 - d3) >= 0 && (d5 - d6) >= 0) return b + (c - b) * ((d4 - d3) / ((d4 - d3) + (d5 - d6)));
  const double denom = 1.0 / (va + vb + vc);
  return a + ab * (vb * denom) + ac * (vc * denom);
}

// True if p is farther than tol from every triangle of m.
bool awayFromSurface(const Prepared& m, Vec3 p, double tol) {
  for (const auto& t : m.t)
    if (distance(p, closestOnTriangle(p, m.v[t[0]], m.v[t[1]], m.v[t[2]])) <= tol) return false;
  return true;
}

// Segment p0-p1 against triangle abc, inclusive by a small relative tolerance. Segments parallel
// to the triangle's plane are reported as no hit (see the sweep proof: such contacts are seen by
// the soup distance).
bool segmentHitsTriangle(Vec3 p0, Vec3 p1, Vec3 a, Vec3 b, Vec3 c) {
  const Vec3 d = p1 - p0, e1 = b - a, e2 = c - a;
  const Vec3 h = cross(d, e2);
  const double det = dot(e1, h);
  const double scale = norm(d) * norm(e1) * norm(e2);
  if (scale == 0 || std::fabs(det) <= 1e-14 * scale) return false;
  constexpr double kIn = 1e-12;
  const double f = 1.0 / det;
  const Vec3 s = p0 - a;
  const double u = f * dot(s, h);
  if (u < -kIn || u > 1 + kIn) return false;
  const Vec3 q = cross(s, e1);
  const double w = f * dot(d, q);
  if (w < -kIn || u + w > 1 + kIn) return false;
  const double t = f * dot(e2, q);
  return t >= -kIn && t <= 1 + kIn;
}

// ---------------------------------------------------------------------------------------------
// Revolved tessellation (no FCL)

std::vector<Vec2> closedProfile(const std::vector<Vec2>& profile) {
  std::vector<Vec2> pts;
  auto push = [&pts](Vec2 p) {
    if (pts.empty() || !(pts.back() == p)) pts.push_back(p);
  };
  if (profile.front().x > 0) push({0, profile.front().y});
  for (const auto& p : profile) push(p);
  if (profile.back().x > 0) push({0, profile.back().y});
  return pts;
}

// ---------------------------------------------------------------------------------------------
// FCL glue

::fcl::Transform3d toFcl(const Frame& f) {
  ::fcl::Transform3d t = ::fcl::Transform3d::Identity();
  ::fcl::Matrix3d r;
  r << f.x.x, f.y.x, f.z.x, f.x.y, f.y.y, f.z.y, f.x.z, f.y.z, f.z.z;
  t.linear() = r;
  t.translation() = ::fcl::Vector3d(f.origin.x, f.origin.y, f.origin.z);
  return t;
}

Vec3 fromFcl(const ::fcl::Vector3d& v) { return {v[0], v[1], v[2]}; }

Result<std::shared_ptr<Model>> buildModel(const std::vector<Vec3>& v, const std::vector<Tri>& t) {
  std::vector<::fcl::Vector3d> ps;
  ps.reserve(v.size());
  for (const auto& p : v) ps.emplace_back(p.x, p.y, p.z);
  std::vector<::fcl::Triangle> ts;
  ts.reserve(t.size());
  for (const auto& tri : t) ts.emplace_back(tri[0], tri[1], tri[2]);
  auto model = std::make_shared<Model>();
  if (model->beginModel(static_cast<int>(ts.size()), static_cast<int>(ps.size())) != ::fcl::BVH_OK ||
      model->addSubModel(ps, ts) != ::fcl::BVH_OK || model->endModel() != ::fcl::BVH_OK)
    return makeError(ErrorCode::kGeometry, "FCL could not build the bounding-volume hierarchy");
  return model;
}

struct Body {
  std::string name;
  int group = 0;
  Frame pose;
  Prepared mesh;                   // local coordinates
  std::shared_ptr<Model> model;    // local coordinates
  std::vector<Box3> nodeBoxes;     // per BVH node: world box of its triangles at `pose`
};

Box3 unite(const Box3& a, const Box3& b);
double boxDistance(const Box3& a, const Box3& b);

// World boxes of every BVH node of b at b.pose, bottom-up from the triangles (our own boxes,
// not FCL's fitted volumes): a leaf's box holds its triangle's posed vertices, a parent's the
// union of its children. Recomputed whenever the pose or the geometry changes.
void computeNodeBoxes(Body& b) {
  const Model& m = *b.model;
  const int n = m.getNumBVs();
  b.nodeBoxes.assign(static_cast<std::size_t>(std::max(n, 0)), Box3{});
  if (n <= 0) return;
  std::vector<std::pair<int, bool>> stack{{0, false}};
  while (!stack.empty()) {
    auto [i, done] = stack.back();
    stack.pop_back();
    const auto& node = m.getBV(i);
    if (node.isLeaf()) {
      const ::fcl::Triangle& t = m.tri_indices[node.primitiveId()];
      Box3 box;
      for (int k = 0; k < 3; ++k) {
        const ::fcl::Vector3d& q = m.vertices[t[k]];
        const Vec3 w = b.pose.toParent(Vec3{q[0], q[1], q[2]});
        box = k == 0 ? Box3{w, w} : unite(box, Box3{w, w});
      }
      b.nodeBoxes[static_cast<std::size_t>(i)] = box;
    } else if (done) {
      b.nodeBoxes[static_cast<std::size_t>(i)] = unite(b.nodeBoxes[static_cast<std::size_t>(node.leftChild())],
                                                       b.nodeBoxes[static_cast<std::size_t>(node.rightChild())]);
    } else {
      stack.push_back({i, true});
      stack.push_back({node.leftChild(), false});
      stack.push_back({node.rightChild(), false});
    }
  }
}

// Fast path of the soup test (FclOptions::fastPaths): is any soup triangle (vertices v,
// world coordinates) within distance c of any triangle of body o? For each soup triangle, o's
// BVH is walked with the node boxes above, dropping a node only when its box is farther than
// c + 1e-6 from the triangle's box (box distance is a lower bound on the distance of anything
// inside; the 1e-6 mm covers the rounding between our posed vertices and FCL's), and it stops
// at the first pair within c. Leaf distances use the very call fcl::distance makes for the
// soup model against o (TriangleDistance::triDistance, soup triangle first at the identity,
// o's triangle with o's transform), on the same coordinates. For review: fcl::distance's
// result is <= c exactly when some pair is within c (it returns the least pair distance it
// measured, and skips nodes only when their bound is not below its current least), so both
// answer the same question; FCL's skipping can differ only by the rounding of its own node
// bounds (~1e-12 mm), and no soup BVH has to be built.
bool soupWithin(const std::vector<Vec3>& v, const std::vector<std::array<std::uint32_t, 3>>& t, const Body& o,
                double c) {
  const Model& m = *o.model;   // callers make sure o.nodeBoxes is filled
  const ::fcl::Transform3d tfb = toFcl(o.pose);
  const double reach = c + 1e-6;
  std::vector<int> stack;
  for (const auto& tri : t) {
    const Vec3 &a = v[tri[0]], &b = v[tri[1]], &cc = v[tri[2]];
    const Box3 tb{{std::min({a.x, b.x, cc.x}), std::min({a.y, b.y, cc.y}), std::min({a.z, b.z, cc.z})},
                  {std::max({a.x, b.x, cc.x}), std::max({a.y, b.y, cc.y}), std::max({a.z, b.z, cc.z})}};
    const ::fcl::Vector3d s0(a.x, a.y, a.z), s1(b.x, b.y, b.z), s2(cc.x, cc.y, cc.z);
    stack.assign(1, 0);
    while (!stack.empty()) {
      const int j = stack.back();
      stack.pop_back();
      if (!(boxDistance(tb, o.nodeBoxes[static_cast<std::size_t>(j)]) <= reach)) continue;
      const auto& node = m.getBV(j);
      if (node.isLeaf()) {
        const ::fcl::Triangle& ot = m.tri_indices[node.primitiveId()];
        ::fcl::Vector3d p, q;
        const double d = ::fcl::detail::TriangleDistance<double>::triDistance(
            s0, s1, s2, m.vertices[ot[0]], m.vertices[ot[1]], m.vertices[ot[2]], tfb, p, q);
        if (d <= c) return true;
        continue;
      }
      stack.push_back(node.rightChild());
      stack.push_back(node.leftChild());
    }
  }
  return false;
}

Box3 worldBox(const Prepared& m, const Frame& pose) {
  Box3 b;
  bool first = true;
  for (int i = 0; i < 8; ++i) {
    const Vec3 local{(i & 1) ? m.box.max.x : m.box.min.x, (i & 2) ? m.box.max.y : m.box.min.y,
                     (i & 4) ? m.box.max.z : m.box.min.z};
    const Vec3 p = pose.toParent(local);
    if (first) {
      b = Box3{p, p};
      first = false;
    }
    b.min = {std::min(b.min.x, p.x), std::min(b.min.y, p.y), std::min(b.min.z, p.z)};
    b.max = {std::max(b.max.x, p.x), std::max(b.max.y, p.y), std::max(b.max.z, p.z)};
  }
  // Rotated boxes: pad by a relative rounding margin so the box stays conservative.
  const double pad = 1e-9 * (1.0 + std::fabs(pose.origin.x) + std::fabs(pose.origin.y) + std::fabs(pose.origin.z) +
                             norm(m.box.max - m.box.min));
  b.min = b.min - Vec3{pad, pad, pad};
  b.max = b.max + Vec3{pad, pad, pad};
  return b;
}

Box3 unite(const Box3& a, const Box3& b) {
  return {{std::min(a.min.x, b.min.x), std::min(a.min.y, b.min.y), std::min(a.min.z, b.min.z)},
          {std::max(a.max.x, b.max.x), std::max(a.max.y, b.max.y), std::max(a.max.z, b.max.z)}};
}

// Lower bound on the distance between anything in a and anything in b.
double boxDistance(const Box3& a, const Box3& b) {
  const double dx = std::max({0.0, b.min.x - a.max.x, a.min.x - b.max.x});
  const double dy = std::max({0.0, b.min.y - a.max.y, a.min.y - b.max.y});
  const double dz = std::max({0.0, b.min.z - a.max.z, a.min.z - b.max.z});
  return std::sqrt(dx * dx + dy * dy + dz * dz);
}

struct WorldTri {
  Vec3 p[3];
  Vec3 n;  // unit normal, zero if degenerate
};

WorldTri worldTri(const Body& b, const Frame& pose, std::size_t i) {
  WorldTri w;
  for (int k = 0; k < 3; ++k) w.p[k] = pose.toParent(b.mesh.v[b.mesh.t[i][k]]);
  w.n = normalized(cross(w.p[1] - w.p[0], w.p[2] - w.p[0]));
  return w;
}

// Interval of t along direction l of the part of triangle `a` on the plane of `b` (signed
// distances s), or empty.
bool crossingInterval(const WorldTri& a, const double s[3], Vec3 l, double& lo, double& hi) {
  lo = std::numeric_limits<double>::infinity();
  hi = -lo;
  for (int i = 0; i < 3; ++i) {
    const int j = (i + 1) % 3;
    if (std::fabs(s[i]) <= kGeomEps) {
      lo = std::min(lo, dot(a.p[i], l));
      hi = std::max(hi, dot(a.p[i], l));
    }
    if ((s[i] > kGeomEps && s[j] < -kGeomEps) || (s[i] < -kGeomEps && s[j] > kGeomEps)) {
      const Vec3 x = a.p[i] + (a.p[j] - a.p[i]) * (s[i] / (s[i] - s[j]));
      lo = std::min(lo, dot(x, l));
      hi = std::max(hi, dot(x, l));
    }
  }
  return lo <= hi;
}

// Surfaces cross transversally along a segment of positive length: interiors overlap.
bool transversal(const WorldTri& a, const WorldTri& b) {
  if (norm(a.n) == 0 || norm(b.n) == 0) return false;
  double sa[3], sb[3];
  for (int i = 0; i < 3; ++i) {
    sa[i] = dot(a.p[i] - b.p[0], b.n);
    sb[i] = dot(b.p[i] - a.p[0], a.n);
  }
  auto straddles = [](const double s[3]) {
    return std::max({s[0], s[1], s[2]}) > kGeomEps && std::min({s[0], s[1], s[2]}) < -kGeomEps;
  };
  if (!straddles(sa) || !straddles(sb)) return false;
  const Vec3 l = normalized(cross(a.n, b.n));
  if (norm(l) == 0) return false;
  double alo, ahi, blo, bhi;
  if (!crossingInterval(a, sa, l, alo, ahi) || !crossingInterval(b, sb, l, blo, bhi)) return false;
  return std::min(ahi, bhi) - std::max(alo, blo) > kGeomEps;
}

double area2(const std::vector<Vec2>& poly) {
  double s = 0;
  for (std::size_t i = 0; i < poly.size(); ++i) s += cross(poly[i], poly[(i + 1) % poly.size()]);
  return 0.5 * s;
}

// Coplanar triangles with the same outward normal and overlapping area: both solids lie on the
// same side of the shared face, so their interiors overlap.
bool coplanarSameSideOverlap(const WorldTri& a, const WorldTri& b) {
  if (norm(a.n) == 0 || norm(b.n) == 0 || dot(a.n, b.n) < 1.0 - 1e-12) return false;
  for (int i = 0; i < 3; ++i)
    if (std::fabs(dot(a.p[i] - b.p[0], b.n)) > kGeomEps) return false;
  // 2D basis in the plane; both triangles are counter-clockwise in it (same normal).
  const Vec3 u = normalized(b.p[1] - b.p[0]);
  const Vec3 w = cross(b.n, u);
  auto to2 = [&](Vec3 p) { return Vec2{dot(p - b.p[0], u), dot(p - b.p[0], w)}; };
  std::vector<Vec2> poly{to2(a.p[0]), to2(a.p[1]), to2(a.p[2])};
  const Vec2 clip[3] = {to2(b.p[0]), to2(b.p[1]), to2(b.p[2])};
  for (int e = 0; e < 3 && !poly.empty(); ++e) {
    const Vec2 c0 = clip[e], c1 = clip[(e + 1) % 3];
    auto side = [&](Vec2 p) { return cross(c1 - c0, p - c0); };
    std::vector<Vec2> next;
    for (std::size_t i = 0; i < poly.size(); ++i) {
      const Vec2 p = poly[i], q = poly[(i + 1) % poly.size()];
      const double sp = side(p), sq = side(q);
      if (sp >= 0) next.push_back(p);
      if ((sp >= 0) != (sq >= 0)) next.push_back(p + (q - p) * (sp / (sp - sq)));
    }
    poly = std::move(next);
  }
  // Overlap region at least about kGeomEps wide (area over its longest extent).
  if (poly.size() < 3) return false;
  double extent = 0;
  for (std::size_t i = 0; i < poly.size(); ++i)
    for (std::size_t j = i + 1; j < poly.size(); ++j) extent = std::max(extent, distance(poly[i], poly[j]));
  return extent > 0 && area2(poly) / extent > kGeomEps;
}

struct PairResult {
  double distance = 0;
  bool penetrating = false;
  Vec3 pa, pb;
};

// Vertices of `b` (posed) strictly inside `a` (posed): inside by winding number and farther than
// kGeomEps from a's surface.
bool strictlyInside(const Body& a, const Frame& poseA, const Body& b, const Frame& poseB,
                    const std::set<std::uint32_t>& vertices) {
  std::size_t n = 0;
  for (auto vi : vertices) {
    if (n++ >= kMaxProbes) break;
    const Vec3 local = poseA.toLocal(poseB.toParent(b.mesh.v[vi]));
    if (inside(a.mesh, local) && awayFromSurface(a.mesh, local, kGeomEps)) return true;
  }
  return false;
}

bool penetrating(const Body& a, const Frame& poseA, const Body& b, const Frame& poseB,
                 const ::fcl::CollisionObjectd& oa, const ::fcl::CollisionObjectd& ob) {
  ::fcl::CollisionRequestd request(kMaxContacts, false);
  ::fcl::CollisionResultd result;
  ::fcl::collide(&oa, &ob, request, result);
  std::vector<::fcl::Contactd> contacts;
  result.getContacts(contacts);
  std::set<std::uint32_t> va, vb;
  for (const auto& c : contacts) {
    const auto ia = static_cast<std::size_t>(c.o1 == oa.collisionGeometry().get() ? c.b1 : c.b2);
    const auto ib = static_cast<std::size_t>(c.o1 == oa.collisionGeometry().get() ? c.b2 : c.b1);
    if (ia >= a.mesh.t.size() || ib >= b.mesh.t.size()) continue;
    const WorldTri ta = worldTri(a, poseA, ia), tb = worldTri(b, poseB, ib);
    if (transversal(ta, tb) || coplanarSameSideOverlap(ta, tb)) return true;
    for (int k = 0; k < 3; ++k) {
      va.insert(a.mesh.t[ia][k]);
      vb.insert(b.mesh.t[ib][k]);
    }
  }
  return strictlyInside(b, poseB, a, poseA, va) || strictlyInside(a, poseA, b, poseB, vb);
}

// Distance between two posed bodies (a is reported first).
PairResult pairDistance(const Body& a, const Frame& poseA, const Body& b, const Frame& poseB) {
  const ::fcl::CollisionObjectd oa(a.model, toFcl(poseA));
  const ::fcl::CollisionObjectd ob(b.model, toFcl(poseB));
  ::fcl::DistanceRequestd request(true);
  request.rel_err = 0;
  request.abs_err = 0;
  ::fcl::DistanceResultd result;
  ::fcl::distance(&oa, &ob, request, result);
  PairResult r;
  r.distance = result.min_distance;
  r.pa = fromFcl(result.nearest_points[0]);
  r.pb = fromFcl(result.nearest_points[1]);
  if (r.distance > kContactEps) {
    // Surfaces apart: one body may contain a whole component of the other.
    for (auto vi : a.mesh.componentVertex) {
      const Vec3 w = poseA.toParent(a.mesh.v[vi]);
      if (inside(b.mesh, poseB.toLocal(w))) return {0.0, true, w, w};
    }
    for (auto vi : b.mesh.componentVertex) {
      const Vec3 w = poseB.toParent(b.mesh.v[vi]);
      if (inside(a.mesh, poseA.toLocal(w))) return {0.0, true, w, w};
    }
    return r;
  }
  r.distance = 0.0;
  r.penetrating = penetrating(a, poseA, b, poseB, oa, ob);
  return r;
}

bool validFrame(const Frame& f) { return finite(f.origin) && finite(f.x) && finite(f.y) && finite(f.z) && f.isValid(); }

bool sameAxes(const Frame& a, const Frame& b) {
  auto close = [](Vec3 u, Vec3 v) {
    return std::fabs(u.x - v.x) <= 1e-12 && std::fabs(u.y - v.y) <= 1e-12 && std::fabs(u.z - v.z) <= 1e-12;
  };
  return close(a.x, b.x) && close(a.y, b.y) && close(a.z, b.z);
}

Error internal(const char* what) { return makeError(ErrorCode::kInternal, std::string("FCL error: ") + what); }

// ---------------------------------------------------------------------------------------------

class FclCollisionWorld final : public CollisionWorld {
 public:
  explicit FclCollisionWorld(bool fastPaths) : fast_(fastPaths) {}

  Result<CollisionBodyId> addBody(const std::string& name, const CollisionGeometry& geometry, int group) override {
    if (name.empty()) return makeError(ErrorCode::kInvalidArgument, "body name is empty");
    for (const auto& b : bodies_)
      if (b.name == name) return makeError(ErrorCode::kInvalidArgument, "duplicate body name: " + name);
    Body body;
    body.name = name;
    body.group = group;
    if (auto s = load(body, geometry); !s.ok()) return s.error();
    computeNodeBoxes(body);
    bodies_.push_back(std::move(body));
    return CollisionBodyId{bodies_.size()};
  }

  Status setGeometry(CollisionBodyId id, const CollisionGeometry& geometry) override {
    Body* b = find(id);
    if (!b) return makeError(ErrorCode::kNotFound, "no such body");
    Body fresh;
    if (auto s = load(fresh, geometry); !s.ok()) return s;
    b->mesh = std::move(fresh.mesh);
    b->model = std::move(fresh.model);
    computeNodeBoxes(*b);
    return Status::Ok();
  }

  Status setPose(CollisionBodyId id, const Frame& pose) override {
    Body* b = find(id);
    if (!b) return makeError(ErrorCode::kNotFound, "no such body");
    if (!validFrame(pose)) return makeError(ErrorCode::kInvalidArgument, "pose is not an orthonormal right-handed frame");
    b->pose = pose;
    computeNodeBoxes(*b);
    return Status::Ok();
  }

  Status ignorePair(CollisionBodyId a, CollisionBodyId b) override {
    if (!find(a) || !find(b)) return makeError(ErrorCode::kNotFound, "no such body");
    if (a == b) return makeError(ErrorCode::kInvalidArgument, "a body cannot be paired with itself");
    ignored_.insert({std::min(a.value, b.value), std::max(a.value, b.value)});
    return Status::Ok();
  }

  Result<std::string> name(CollisionBodyId id) const override {
    const Body* b = find(id);
    if (!b) return makeError(ErrorCode::kNotFound, "no such body");
    return b->name;
  }

  Result<std::vector<Proximity>> query(double clearance) const override {
    if (!std::isfinite(clearance) || clearance < 0)
      return makeError(ErrorCode::kInvalidArgument, "clearance must be finite and >= 0");
    try {
      std::vector<Box3> boxes;
      for (const auto& b : bodies_) boxes.push_back(worldBox(b.mesh, b.pose));
      std::vector<Proximity> out;
      for (std::uint64_t i = 1; i <= bodies_.size(); ++i)
        for (std::uint64_t j = i + 1; j <= bodies_.size(); ++j) {
          if (filtered(CollisionBodyId{i}, CollisionBodyId{j})) continue;
          if (boxDistance(boxes[i - 1], boxes[j - 1]) > clearance) continue;
          const Body& a = bodies_[i - 1];
          const Body& b = bodies_[j - 1];
          const PairResult r = pairDistance(a, a.pose, b, b.pose);
          if (r.distance <= clearance) out.push_back(toProximity(CollisionBodyId{i}, CollisionBodyId{j}, r));
        }
      return out;
    } catch (const std::exception& e) {
      return internal(e.what());
    } catch (...) {
      return internal("unknown exception");
    }
  }

  Result<std::optional<SweepContact>> sweep(CollisionBodyId moving, const Frame& from, const Frame& to,
                                            double clearance) const override {
    const Body* mp = find(moving);
    if (!mp) return makeError(ErrorCode::kNotFound, "no such body");
    if (!std::isfinite(clearance) || clearance < 0)
      return makeError(ErrorCode::kInvalidArgument, "clearance must be finite and >= 0");
    if (!validFrame(from) || !validFrame(to))
      return makeError(ErrorCode::kInvalidArgument, "sweep frames must be orthonormal and right-handed");
    if (!sameAxes(from, to)) return makeError(ErrorCode::kInvalidArgument, "sweep must be a pure translation (axes differ)");
    try {
      return sweepImpl(moving, *mp, from, to, clearance);
    } catch (const std::exception& e) {
      return internal(e.what());
    } catch (...) {
      return internal("unknown exception");
    }
  }

 private:
  static Status load(Body& body, const CollisionGeometry& geometry) {
    try {
      Mesh tess;
      const Mesh* mesh = &geometry.mesh;
      if (geometry.kind == CollisionGeometry::Kind::kRevolved) {
        auto t = tessellateRevolved(geometry.profile, kFclRevolvedMaxOversize);
        if (!t.ok()) return t.error();
        tess = std::move(t).value();
        mesh = &tess;
      }
      auto prepared = prepare(*mesh);
      if (!prepared.ok()) return prepared.error();
      auto model = buildModel(prepared.value().v, prepared.value().t);
      if (!model.ok()) return model.error();
      body.mesh = std::move(prepared).value();
      body.model = std::move(model).value();
      return Status::Ok();
    } catch (const std::exception& e) {
      return internal(e.what());
    } catch (...) {
      return internal("unknown exception");
    }
  }

  const Body* find(CollisionBodyId id) const {
    if (!id.valid() || id.value > bodies_.size()) return nullptr;
    return &bodies_[id.value - 1];
  }
  Body* find(CollisionBodyId id) {
    if (!id.valid() || id.value > bodies_.size()) return nullptr;
    return &bodies_[id.value - 1];
  }

  bool filtered(CollisionBodyId a, CollisionBodyId b) const {
    const Body& ba = bodies_[a.value - 1];
    const Body& bb = bodies_[b.value - 1];
    if (ba.group != 0 && ba.group == bb.group) return true;
    return ignored_.count({std::min(a.value, b.value), std::max(a.value, b.value)}) > 0;
  }

  static Proximity toProximity(CollisionBodyId first, CollisionBodyId second, const PairResult& r) {
    Proximity p;
    p.first = first;
    p.second = second;
    p.distance = r.distance;
    p.penetrating = r.penetrating;
    p.pointOnFirst = r.pa;
    p.pointOnSecond = r.pb;
    return p;
  }

  // Proximity of moving body (at pose) and other, ordered by id.
  Proximity proximityAt(CollisionBodyId moving, const Frame& pose, CollisionBodyId other) const {
    const Body& m = bodies_[moving.value - 1];
    const Body& o = bodies_[other.value - 1];
    if (moving < other) return toProximity(moving, other, pairDistance(m, pose, o, o.pose));
    return toProximity(other, moving, pairDistance(o, o.pose, m, pose));
  }

  // Fast path for "pairDistance(m at pose, o).distance <= c" (fastPaths). pairDistance is 0
  // when FCL's surface distance is <= kContactEps or one solid holds a component of the other,
  // else FCL's surface distance; so the answer is yes exactly when some triangle pair is within
  // max(c, kContactEps) (soupWithin on m's posed triangles; same remark on rounding there) or
  // the containment test of pairDistance (the same code, run when the surfaces are farther
  // apart than kContactEps) finds a component inside.
  static bool pairWithin(const Body& m, const Frame& pose, const Body& o, double c) {
    std::vector<Vec3> v;
    v.reserve(m.mesh.v.size());
    for (const auto& p : m.mesh.v) v.push_back(pose.toParent(p));
    if (soupWithin(v, m.mesh.t, o, std::max(c, kContactEps))) return true;
    for (auto vi : m.mesh.componentVertex)
      if (inside(o.mesh, o.pose.toLocal(pose.toParent(m.mesh.v[vi])))) return true;
    for (auto vi : o.mesh.componentVertex)
      if (inside(m.mesh, pose.toLocal(o.pose.toParent(o.mesh.v[vi])))) return true;
    return false;
  }

  // clean(ta, tb) of the proof in the file comment, for moving body m against other body o.
  //
  // Fast path inside clean() (fast_): soup triangles whose bounding box is farther than
  // clearance + 1e-6 mm from o's world box (worldBox, padded for rounding) are left out of the
  // soup model. Each left-out triangle is then farther than the clearance from every point of
  // o, so the soup is within the clearance of o exactly when a kept triangle is, and the kept
  // triangles have the same vertex coordinates as in the full soup (the distances FCL computes
  // for them are the same numbers). If no triangle is kept, the distance part holds. The
  // component-vertex part below is unchanged. Only the BVH built over the kept triangles
  // differs, which can matter only for a soup distance within FCL's rounding (~1e-9 mm) of the
  // clearance.
  //
  // Contact tolerance: the static query (pairDistance) reports a surface distance at or below
  // kContactEps as contact (0), so a pose is "within c" when the distance is <= max(c, kContactEps).
  // The soup tests below use that same bound (`reach`); with a bare "<= clearance" a sweep with
  // clearance 0 would miss an end touch the static query reports (review finding 6).
  bool clean(const Body& m, const Frame& from, Vec3 delta, double ta, double tb, const Body& o,
             double clearance) const {
    const double reach = std::max(clearance, kContactEps);
    Frame poseA = from, poseB = from;
    poseA.origin = from.origin + delta * ta;
    poseB.origin = from.origin + delta * tb;
    const Vec3 step = delta * (tb - ta);
    if (norm(step) <= 1e-12) return pairDistance(m, poseA, o, o.pose).distance > clearance;
    std::vector<Vec3> v;
    std::vector<Tri> t;
    soup(m, poseA, poseB, v, t);
    if (fast_ && !o.nodeBoxes.empty()) {
      const Box3 ob = worldBox(o.mesh, o.pose);
      const double keep = reach + 1e-6;
      std::size_t kept = 0;
      for (const auto& tri : t) {
        const Vec3 &a = v[tri[0]], &b = v[tri[1]], &c = v[tri[2]];
        const Box3 tb3{{std::min({a.x, b.x, c.x}), std::min({a.y, b.y, c.y}), std::min({a.z, b.z, c.z})},
                       {std::max({a.x, b.x, c.x}), std::max({a.y, b.y, c.y}), std::max({a.z, b.z, c.z})}};
        if (!(boxDistance(tb3, ob) > keep)) t[kept++] = tri;
      }
      t.resize(kept);
      if (soupWithin(v, t, o, reach)) return false;
      return componentsOutside(m, poseA, step, o);
    }
    auto model = buildModel(v, t);
    if (!model.ok()) throw std::runtime_error(model.error().message);  // caught in sweep()
    const ::fcl::CollisionObjectd os(model.value(), ::fcl::Transform3d::Identity());
    return cleanWithSoup(m, poseA, step, o, reach, os);
  }

  // Soup: body at ta (vertices 0..n-1), at tb (n..2n-1), and edge parallelograms.
  static void soup(const Body& m, const Frame& poseA, const Frame& poseB, std::vector<Vec3>& v, std::vector<Tri>& t) {
    const auto n = static_cast<std::uint32_t>(m.mesh.v.size());
    v.clear();
    t.clear();
    v.reserve(2 * n);
    for (const auto& p : m.mesh.v) v.push_back(poseA.toParent(p));
    for (const auto& p : m.mesh.v) v.push_back(poseB.toParent(p));
    t.reserve(2 * m.mesh.t.size() + 2 * m.mesh.edges.size());
    for (const auto& tri : m.mesh.t) {
      t.push_back(tri);
      t.push_back({tri[0] + n, tri[1] + n, tri[2] + n});
    }
    for (const auto& [i, j] : m.mesh.edges) {
      t.push_back({i, j, j + n});
      t.push_back({i, j + n, i + n});
    }
  }

  // `reach`: max(clearance, kContactEps), see clean().
  bool cleanWithSoup(const Body& m, const Frame& poseA, Vec3 step, const Body& o, double reach,
                     const ::fcl::CollisionObjectd& os) const {
    const ::fcl::CollisionObjectd oo(o.model, toFcl(o.pose));
    ::fcl::DistanceRequestd request(false);
    request.rel_err = 0;
    request.abs_err = 0;
    ::fcl::DistanceResultd result;
    ::fcl::distance(&os, &oo, request, result);
    if (result.min_distance <= reach) return false;
    return componentsOutside(m, poseA, step, o);
  }

  // A component of o entirely inside the swept solid: its vertex q is in some m(s), i.e. the
  // segment q - u * step (u in [0, 1]) meets m at ta. True if no component is.
  static bool componentsOutside(const Body& m, const Frame& poseA, Vec3 step, const Body& o) {
    const Vec3 dl = poseA.directionToLocal(step);
    for (auto vi : o.mesh.componentVertex) {
      const Vec3 q = poseA.toLocal(o.pose.toParent(o.mesh.v[vi]));
      if (inside(m.mesh, q)) return false;
      for (const auto& tri : m.mesh.t)
        if (segmentHitsTriangle(q, q - dl, m.mesh.v[tri[0]], m.mesh.v[tri[1]], m.mesh.v[tri[2]])) return false;
    }
    return true;
  }

  Result<std::optional<SweepContact>> sweepImpl(CollisionBodyId moving, const Body& m, const Frame& from,
                                                const Frame& to, double clearance) const {
    Frame target = from;
    target.origin = to.origin;  // same axes (checked): use from's axes exactly
    const Vec3 delta = to.origin - from.origin;
    const Box3 sweptBox = unite(worldBox(m.mesh, from), worldBox(m.mesh, target));
    double best = 2.0;
    CollisionBodyId bestOther;
    for (std::uint64_t j = 1; j <= bodies_.size(); ++j) {
      const CollisionBodyId other{j};
      if (other == moving || filtered(moving, other)) continue;
      const Body& o = bodies_[j - 1];
      if (boxDistance(sweptBox, worldBox(o.mesh, o.pose)) > clearance) continue;
      if (fast_ && !o.nodeBoxes.empty() ? pairWithin(m, from, o, clearance)
                                        : pairDistance(m, from, o, o.pose).distance <= clearance) {
        best = 0.0;
        bestOther = other;
        break;  // lowest id with contact at t = 0
      }
      const double limit = std::min(best, 1.0);
      if (clean(m, from, delta, 0.0, limit, o, clearance)) continue;
      double lo = 0.0, hi = limit;
      while (hi - lo > kFclSweepTolerance) {
        const double mid = 0.5 * (lo + hi);
        if (clean(m, from, delta, lo, mid, o, clearance))
          lo = mid;
        else
          hi = mid;
      }
      if (lo < best) {
        best = lo;
        bestOther = other;
      }
    }
    if (!bestOther.valid()) return std::optional<SweepContact>{};
    Frame at = from;
    at.origin = from.origin + delta * best;
    SweepContact c;
    c.t = best;
    c.at = proximityAt(moving, at, bestOther);
    return std::optional<SweepContact>{c};
  }

  bool fast_ = true;
  std::vector<Body> bodies_;   // index = id - 1
  std::set<std::pair<std::uint64_t, std::uint64_t>> ignored_;
};

}  // namespace

int circumscribedSides(double r, double maxOversize) {
  constexpr int kMin = 16, kMax = 1 << 16;
  if (!(r > 0) || !(maxOversize > 0)) return kMin;
  int n = static_cast<int>(std::ceil(kPi / std::acos(r / (r + maxOversize))));
  n = std::clamp(n, kMin, kMax);
  while (n < kMax && r * (1.0 / std::cos(kPi / n) - 1.0) > maxOversize) ++n;
  return n;
}

Result<Mesh> tessellateRevolved(const std::vector<Vec2>& profile, double maxOversize) {
  if (profile.size() < 2) return makeError(ErrorCode::kInvalidArgument, "revolved profile needs at least 2 points");
  if (!(maxOversize > 0)) return makeError(ErrorCode::kInvalidArgument, "maxOversize must be > 0");
  double rMax = 0;
  for (const auto& p : profile) {
    if (!std::isfinite(p.x) || !std::isfinite(p.y) || p.x < 0)
      return makeError(ErrorCode::kInvalidArgument, "revolved profile point with radius < 0 or not finite");
    rMax = std::max(rMax, p.x);
  }
  if (rMax <= 0) return makeError(ErrorCode::kInvalidArgument, "revolved profile encloses no volume");
  const std::vector<Vec2> pts = closedProfile(profile);
  const int n = circumscribedSides(rMax, maxOversize);
  const double grow = 1.0 / std::cos(kPi / n);
  Mesh m;
  std::vector<std::uint32_t> first(pts.size());  // first vertex of each ring (or the axis vertex)
  for (std::size_t i = 0; i < pts.size(); ++i) {
    first[i] = static_cast<std::uint32_t>(m.vertices.size());
    if (pts[i].x == 0) {
      m.vertices.push_back({0, 0, pts[i].y});
      continue;
    }
    const double rr = pts[i].x * grow;
    for (int k = 0; k < n; ++k) {
      const double a = 2.0 * kPi * k / n;
      m.vertices.push_back({rr * std::cos(a), rr * std::sin(a), pts[i].y});
    }
  }
  const auto un = static_cast<std::uint32_t>(n);
  for (std::size_t i = 0; i + 1 < pts.size(); ++i) {
    const bool ringA = pts[i].x > 0, ringB = pts[i + 1].x > 0;
    for (std::uint32_t k = 0; k < un; ++k) {
      const std::uint32_t k1 = (k + 1) % un;
      const std::uint32_t a = first[i] + (ringA ? k : 0), b = first[i] + (ringA ? k1 : 0);
      const std::uint32_t c = first[i + 1] + (ringB ? k1 : 0), d = first[i + 1] + (ringB ? k : 0);
      if (ringA) m.indices.insert(m.indices.end(), {a, b, c});
      if (ringB) m.indices.insert(m.indices.end(), {a, c, d});
    }
  }
  const double vol = signedVolume(m);
  if (std::fabs(vol) <= 1e-12) return makeError(ErrorCode::kInvalidArgument, "revolved profile encloses no volume");
  if (vol < 0)
    for (std::size_t k = 0; k < m.indices.size(); k += 3) std::swap(m.indices[k + 1], m.indices[k + 2]);
  return m;
}

std::unique_ptr<CollisionWorld> makeFclCollisionWorld() { return std::make_unique<FclCollisionWorld>(true); }

std::unique_ptr<CollisionWorld> makeFclCollisionWorld(const FclOptions& options) {
  return std::make_unique<FclCollisionWorld>(options.fastPaths);
}

}  // namespace cam::adapters
