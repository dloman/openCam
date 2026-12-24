// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
#include "engine/stock/heightmap/heightmap_stock.h"

#include <algorithm>
#include <cmath>
#include <limits>

#include "engine/types/curve2d.h"
#include "engine/types/units.h"

namespace cam::stock {
namespace {

constexpr double kEps = 1e-9;

// Height of the cutter's cutting surface above its tip at radial distance d (d <= R).
double profileOffset(const Cutter& c, double d) {
  const double R = 0.5 * c.diameter;
  switch (c.shape) {
    case CutterShape::kBall:
      return R - std::sqrt(std::max(0.0, R * R - d * d));
    case CutterShape::kBull: {
      const double r = std::min(c.cornerRadius, R);
      const double flat = R - r;
      if (d <= flat) return 0.0;
      const double e = d - flat;
      return r - std::sqrt(std::max(0.0, r * r - e * e));
    }
    case CutterShape::kDrill:
    case CutterShape::kSpotDrill:
    case CutterShape::kChamfer: {
      if (c.tipAngle <= 0.0) return 0.0;
      const double half = 0.5 * c.tipAngle;
      const double flatR = 0.5 * c.tipDiameter;
      return d <= flatR ? 0.0 : (d - flatR) / std::tan(half);
    }
    default:
      return 0.0;  // flat, face mill, tap, thread mill
  }
}

bool isFlatProfile(const Cutter& c) {
  return profileOffset(c, 0.5 * c.diameter) == 0.0;
}

struct Seg {
  Vec3 a, b;
};

// Parameter interval [t0, t1] within [0, 1] where the horizontal distance from the moving axis
// a->b to point p is <= radius. Returns false if empty.
bool feasibleInterval(const Seg& s, Vec2 p, double radius, double& t0, double& t1) {
  const Vec2 a = xy(s.a), d = xy(s.b) - xy(s.a);
  const double A = dot(d, d);
  const Vec2 w = a - p;
  const double C = dot(w, w) - radius * radius;
  if (A < 1e-18) {
    if (C > 0.0) return false;
    t0 = 0.0; t1 = 1.0;
    return true;
  }
  const double B = 2.0 * dot(w, d);
  const double disc = B * B - 4.0 * A * C;
  if (disc < 0.0) return false;
  const double sq = std::sqrt(disc);
  t0 = std::max(0.0, (-B - sq) / (2.0 * A));
  t1 = std::min(1.0, (-B + sq) / (2.0 * A));
  return t0 <= t1;
}

// Lowest height reached at cell center p by the tool (tip plus profile) sweeping segment s.
// Returns +inf if the tool never covers p.
double lowestAt(const Seg& s, Vec2 p, const Cutter& c) {
  const double R = 0.5 * c.diameter;
  double t0, t1;
  if (!feasibleInterval(s, p, R + kEps, t0, t1)) return std::numeric_limits<double>::infinity();
  auto zAt = [&](double t) { return s.a.z + (s.b.z - s.a.z) * t; };
  if (isFlatProfile(c)) return std::min(zAt(t0), zAt(t1));
  const Vec2 a = xy(s.a), d = xy(s.b) - xy(s.a);
  auto bottomAt = [&](double t) {
    const double dist = std::min(R, norm(a + d * t - p));
    return zAt(t) + profileOffset(c, dist);
  };
  double best = std::min(bottomAt(t0), bottomAt(t1));
  const double A = dot(d, d);
  if (A > 1e-18) {
    const double tc = std::clamp(-dot(a - p, d) / A, t0, t1);  // closest approach
    best = std::min(best, bottomAt(tc));
  }
  constexpr int kSamples = 16;
  for (int k = 1; k < kSamples; ++k) best = std::min(best, bottomAt(t0 + (t1 - t0) * k / kSamples));
  return best;
}

// A height that lowestAt(s, p, c) cannot go below, as computed, for any cell centre p; cheap
// (no sampling). remove() skips a cell when this is at or above the cell's height: lowestAt()
// would then return at least that height minus rounding, never below the height minus kEps,
// so the cell would not change and no issue would be reported. Same result, less work.
//
// For review. Every value lowestAt() takes is zAt(t) + profileOffset(c, min(R, dist(t))) at some
// t in [0, 1] (or zAt(t0) / zAt(t1) for a flat profile, where the offset is 0):
//   - zAt(t) >= min(a.z, b.z) up to one rounding of a value of the size of z;
//   - dist(t), the horizontal distance from p to the tip at t, is at least dmin, the distance
//     from p to the whole XY segment (closest point below), up to rounding of the coordinates
//     (far below 1e-12 mm for coordinates under 1e3 mm) and, for a segment shorter than 1e-9 mm
//     in XY (A <= 1e-18, taken as a point here), its length; dlow = dmin - 1e-8 mm covers both;
//   - profileOffset(c, d) is monotone in d as computed (floating-point -, *, / by a constant
//     and sqrt are monotone): nondecreasing for ball, bull and cones with 0 < tip angle < 180
//     deg, nonincreasing for a cone with a tip angle above 180 deg, 0 otherwise; so its least
//     value over [min(R, dlow), R] is at one of the two ends.
// The sum is rounded once more. All these errors are below 1e-12 mm, and the skip needs the
// bound to reach the height itself, kEps (1e-9 mm) above the threshold remove() tests.
double lowestBound(const Seg& s, Vec2 p, const Cutter& c) {
  const double R = 0.5 * c.diameter;
  const Vec2 a = xy(s.a), d = xy(s.b) - xy(s.a);
  const double A = dot(d, d);
  const double t = A > 1e-18 ? std::clamp(-dot(a - p, d) / A, 0.0, 1.0) : 0.0;
  const double dlow = std::max(0.0, norm(a + d * t - p) - 1e-8);
  const double offset = std::min(profileOffset(c, std::min(R, dlow)), profileOffset(c, R));
  return std::min(s.a.z, s.b.z) + offset;
}

// Expand a toolpath into straight segments (arcs subdivided). Returns kUnsupported for arcs
// outside the XY plane.
Status segmentsOf(const Toolpath& tp, double chordTol, std::vector<Seg>& segs, std::vector<std::size_t>& moveOf,
                  std::vector<bool>& rapid) {
  Vec3 pos = tp.start;
  for (std::size_t mi = 0; mi < tp.moves.size(); ++mi) {
    const Move& m = tp.moves[mi];
    if (const auto* l = std::get_if<LinearMove>(&m)) {
      segs.push_back({pos, l->to});
      moveOf.push_back(mi);
      rapid.push_back(l->type == MoveType::kRapid);
      pos = l->to;
      continue;
    }
    const auto& arc = std::get<ArcMove>(m);
    if (arc.plane != Plane::kXY) return makeError(ErrorCode::kUnsupported, "heightmap: arcs outside XY");
    const ArcSeg2 a2{xy(pos), xy(arc.to), xy(arc.center), arc.ccw};
    const double r = radius(a2);
    double th = sweep(a2);
    if (arc.turns > 0) th += (arc.ccw ? 1.0 : -1.0) * kTwoPi * arc.turns;
    // Chord error r(1 - cos(dθ/2)) <= chordTol.
    double dth = r > chordTol ? 2.0 * std::acos(std::max(-1.0, 1.0 - chordTol / r)) : kPi;
    const int n = std::max(4, static_cast<int>(std::ceil(std::fabs(th) / std::max(dth, 1e-6))));
    const Vec2 s0 = xy(pos) - xy(arc.center);
    Vec3 prev = pos;
    for (int k = 1; k <= n; ++k) {
      const double t = static_cast<double>(k) / n;
      const double ang = th * t;
      const double c = std::cos(ang), sn = std::sin(ang);
      Vec3 q{arc.center.x + s0.x * c - s0.y * sn, arc.center.y + s0.x * sn + s0.y * c,
             pos.z + (arc.to.z - pos.z) * t};
      if (k == n) q = arc.to;
      segs.push_back({prev, q});
      moveOf.push_back(mi);
      rapid.push_back(arc.type == MoveType::kRapid);
      prev = q;
    }
    pos = arc.to;
  }
  return Status::Ok();
}

double holderRadius(const ToolAssembly& t) {
  double r = 0.0;
  for (const auto& p : t.holder.profile) r = std::max(r, p.x);
  return r;
}

// Visit cells whose centers lie within `reach` of the segment's XY footprint.
template <class F>
void forCells(const HeightMapStock::Grid& g, const Seg& s, double reach, F&& f) {
  const double x0 = std::min(s.a.x, s.b.x) - reach, x1 = std::max(s.a.x, s.b.x) + reach;
  const double y0 = std::min(s.a.y, s.b.y) - reach, y1 = std::max(s.a.y, s.b.y) + reach;
  const int i0 = std::max(0, static_cast<int>(std::floor((x0 - g.origin.x) / g.cell)));
  const int i1 = std::min(g.nx - 1, static_cast<int>(std::floor((x1 - g.origin.x) / g.cell)));
  const int j0 = std::max(0, static_cast<int>(std::floor((y0 - g.origin.y) / g.cell)));
  const int j1 = std::min(g.ny - 1, static_cast<int>(std::floor((y1 - g.origin.y) / g.cell)));
  for (int j = j0; j <= j1; ++j)
    for (int i = i0; i <= i1; ++i) f(i, j);
}

}  // namespace

HeightMapStock::HeightMapStock(double resolution) : resolution_(resolution > 0 ? resolution : 0.25) {}

Result<SnapshotId> HeightMapStock::createBox(const Box3& box) {
  if (box.empty() || box.size().x <= 0 || box.size().y <= 0 || box.size().z <= 0)
    return makeError(ErrorCode::kInvalidArgument, "heightmap: empty stock box");
  auto g = std::make_shared<Grid>();
  g->origin = xy(box.min);
  g->cell = resolution_;
  g->nx = std::max(1, static_cast<int>(std::ceil(box.size().x / resolution_)));
  g->ny = std::max(1, static_cast<int>(std::ceil(box.size().y / resolution_)));
  g->bottom = box.min.z;
  g->top = box.max.z;
  g->h.assign(static_cast<std::size_t>(g->nx) * g->ny, box.max.z);
  const std::uint64_t id = next_++;
  snapshots_[id] = std::move(g);
  return SnapshotId{id};
}

Result<std::shared_ptr<const HeightMapStock::Grid>> HeightMapStock::find(SnapshotId id) const {
  auto it = snapshots_.find(id.value);
  if (it == snapshots_.end()) return makeError(ErrorCode::kNotFound, "heightmap: unknown snapshot");
  return it->second;
}

Status HeightMapStock::release(SnapshotId snapshot) {
  if (snapshots_.erase(snapshot.value) == 0) return makeError(ErrorCode::kNotFound, "heightmap: unknown snapshot");
  return Status::Ok();
}

Result<RemovalResult> HeightMapStock::remove(SnapshotId base, const Toolpath& tp, const ToolAssembly& tool) {
  auto src = find(base);
  if (!src.ok()) return src.error();
  if (tool.cutter.diameter <= 0.0) return makeError(ErrorCode::kInvalidArgument, "heightmap: tool diameter must be > 0");
  std::vector<Seg> segs;
  std::vector<std::size_t> moveOf;
  std::vector<bool> isRapid;
  if (auto st = segmentsOf(tp, resolution_ / 4.0, segs, moveOf, isRapid); !st.ok()) return st.error();

  auto g = std::make_shared<Grid>(*src.value());
  RemovalResult out;
  const double R = 0.5 * tool.cutter.diameter;
  const double hr = holderRadius(tool);
  const double cutterMinOffset = std::min(0.0, profileOffset(tool.cutter, R));
  std::size_t lastRapidIssue = static_cast<std::size_t>(-1), lastHolderIssue = static_cast<std::size_t>(-1);

  for (std::size_t k = 0; k < segs.size(); ++k) {
    const Seg& s = segs[k];
    const std::size_t mi = moveOf[k];
    // Holder check before removal (holder is above the tip by stickOut).
    // Skipped when the holder segment never goes below the stock top: the holder cylinder is
    // flat-bottomed, so lowestAt() >= the segment's lowest z >= top >= every cell height, and
    // no cell could report (same result as visiting them, without the cost).
    const double holderLow = std::min(s.a.z, s.b.z) + tool.stickOut;
    if (hr > 0.0 && tool.stickOut > 0.0 && holderLow < g->top) {
      const Seg hs{s.a + Vec3{0, 0, tool.stickOut}, s.b + Vec3{0, 0, tool.stickOut}};
      Cutter holderCyl;
      holderCyl.diameter = 2.0 * hr;
      forCells(*g, hs, hr, [&](int i, int j) {
        if (lastHolderIssue == mi) return;
        if (g->empty(i, j)) return;
        const double low = lowestAt(hs, g->center(i, j), holderCyl);
        if (low < g->at(i, j) - kEps) {
          out.issues.push_back({StockIssue::Kind::kHolderCollision, mi, s.a});
          lastHolderIssue = mi;
        }
      });
    }
    // Same reasoning for the cutter: every height lowestAt() returns is at least the segment's
    // lowest z plus the profile's lowest offset (0, or the cone's offset at R if negative), so
    // a segment wholly above the stock top neither removes nor reports anything.
    if (std::min(s.a.z, s.b.z) + cutterMinOffset >= g->top) continue;
    forCells(*g, s, R, [&](int i, int j) {
      if (g->empty(i, j)) return;  // cut through: nothing left to hit or remove
      double& h = g->at(i, j);
      if (lowestBound(s, g->center(i, j), tool.cutter) >= h) return;  // cannot cut this cell
      const double low = lowestAt(s, g->center(i, j), tool.cutter);
      if (low < h - kEps) {
        if (isRapid[k] && lastRapidIssue != mi) {
          out.issues.push_back({StockIssue::Kind::kRapidIntoStock, mi, s.b});
          lastRapidIssue = mi;
        }
        h = std::max(g->bottom, low);
      }
    });
  }
  const std::uint64_t id = next_++;
  snapshots_[id] = std::move(g);
  out.snapshot = SnapshotId{id};
  return out;
}

Result<bool> HeightMapStock::isClear(SnapshotId snapshot, Vec3 a, Vec3 b, const ToolAssembly& tool) const {
  auto gr = find(snapshot);
  if (!gr.ok()) return gr.error();
  const Grid& g = *gr.value();
  const Seg s{a, b};
  bool clear = true;
  forCells(g, s, 0.5 * tool.cutter.diameter, [&](int i, int j) {
    if (clear && !g.empty(i, j) && lowestAt(s, g.center(i, j), tool.cutter) < g.at(i, j) - kEps)
      clear = false;
  });
  return clear;
}

Result<Region2D> HeightMapStock::materialAtZ(SnapshotId snapshot, double) const {
  auto gr = find(snapshot);
  if (!gr.ok()) return gr.error();
  return makeError(ErrorCode::kUnsupported, "heightmap: materialAtZ arrives with adaptive clearing (M2)");
}

Result<double> HeightMapStock::topAt(SnapshotId snapshot, Vec2 p) const {
  auto gr = find(snapshot);
  if (!gr.ok()) return gr.error();
  const Grid& g = *gr.value();
  const int i = static_cast<int>(std::floor((p.x - g.origin.x) / g.cell));
  const int j = static_cast<int>(std::floor((p.y - g.origin.y) / g.cell));
  if (i < 0 || j < 0 || i >= g.nx || j >= g.ny) return makeError(ErrorCode::kInvalidArgument, "heightmap: point outside stock");
  return g.at(i, j);
}

namespace detail {
double lowestHeight(Vec3 a, Vec3 b, Vec2 p, const Cutter& cutter) { return lowestAt(Seg{a, b}, p, cutter); }
double lowestHeightBound(Vec3 a, Vec3 b, Vec2 p, const Cutter& cutter) { return lowestBound(Seg{a, b}, p, cutter); }
}  // namespace detail

}  // namespace cam::stock
