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
  // How far the real tool tip can be from this straight segment (arc chords; see
  // HeightMapStock::Deviation): at every parameter t the real tip is within dev.horizontal of
  // a + (b - a) t in XY and within dev.vertical of it in Z. Zero for a straight move.
  HeightMapStock::Deviation dev;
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
//
// dev > 0: the real tool's axis is anywhere within dev (horizontally) of the segment's point
// at the same parameter t (arc chords; the caller has already moved the segment in Z by the
// vertical deviation). Then, with d the horizontal distance from p to the segment's point and
// d' the distance from p to the real axis, |d' - d| <= dev, and since the profile P is
// monotone on [0, R] (see lowestBound), P(d') lies between P(max(0, d - dev)) and
// P(min(R, d + dev)):
//   - outer = false (what the real tool surely cuts): the tool of radius R - dev with the
//     profile max(P(max(0, d - dev)), P(min(R, d + dev))). If p is within R - dev of the
//     segment's point, it is within R of every real axis position (d' <= d + dev <= R), and
//     every real position's bottom over p, z + P(d'), is at or below this profile's bottom.
//     So the height returned is at or above where every real tool reaches: removing down to
//     it never removes material the real tool leaves.
//   - outer = true (what the real tool may touch): radius R + dev, profile
//     min(P(max(0, d - dev)), P(min(R, d + dev))). A real position covers p only if
//     d' <= R, so d <= R + dev, and its bottom is at or above this one: if the height returned
//     is not below a cell's height, no real position cuts the cell.
// The samples below are taken at finitely many t, so the minimum found is at or above the true
// minimum over t: removal by it leaves at least as much material as the exact sweep.
// dev == 0 computes exactly what it computed before deviations existed (same operations).
double lowestAt(const Seg& s, Vec2 p, const Cutter& c, double dev = 0.0, bool outer = false) {
  const double R0 = 0.5 * c.diameter;
  const double R = dev == 0.0 ? R0 : outer ? R0 + dev : R0 - dev;
  if (!(R > 0.0)) return std::numeric_limits<double>::infinity();  // inner tool vanished: cuts nothing
  double t0, t1;
  if (!feasibleInterval(s, p, R + kEps, t0, t1)) return std::numeric_limits<double>::infinity();
  auto zAt = [&](double t) { return s.a.z + (s.b.z - s.a.z) * t; };
  if (isFlatProfile(c)) return std::min(zAt(t0), zAt(t1));
  auto profile = [&](double dist) {
    if (dev == 0.0) return profileOffset(c, dist);
    const double lo = profileOffset(c, std::max(0.0, dist - dev)), hi = profileOffset(c, std::min(R0, dist + dev));
    return outer ? std::min(lo, hi) : std::max(lo, hi);
  };
  const Vec2 a = xy(s.a), d = xy(s.b) - xy(s.a);
  auto bottomAt = [&](double t) {
    const double dist = std::min(R, norm(a + d * t - p));
    return zAt(t) + profile(dist);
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
// The bound also holds for lowestAt(s, p, c, dev, false) with dev > 0 (inner tool, used by
// remove() for chords): there the radius is R - dev and every offset taken is
// max(P(max(0, d - dev)), P(min(R, d + dev))) >= P(min(R, d + dev)) with d = min(R - dev,
// dist(t)); either d = R - dev and min(R, d + dev) = R, or d = dist(t) >= dlow and
// min(R, d + dev) lies in [min(R, dlow), R]: in both cases P there is at least the least end
// value above. (The outer tool, dev > 0 and outer = true, is never skipped by this bound.)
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
// outside the XY plane. moveDev (optional, one per move) is the caller's deviation of each
// move (HeightMapStock::removeWithin); it is carried to the move's segments.
//
// Arc chords (for review). The chord vertices are the arc's points at angles th * k / n, and
// the chord's Z is linear in its parameter, as the arc's Z is linear in its angle. Compare the
// chord point C(t) = (1 - t) S(0) + t S(1) with the arc point at the same parameter,
// S(t) = center + r (cos, sin)(phi0 + t D), D = th / n the chord's angle, both at the same Z.
// E(t) = S(t) - C(t) vanishes at t = 0 and t = 1, so E(t) = -integral of G(t, u) S''(u) du
// with the Green's function G >= 0 of -d^2/dt^2 on [0, 1], whose integral is t (1 - t) / 2:
// |E(t)| <= t (1 - t) / 2 * max |S''| <= max |S''| / 8 = r D^2 / 8. Before this bound the chords
// were used as they are: the tool on a chord reached up to r (1 - cos(D / 2)) (<= resolution / 4)
// further toward the arc's centre than the real tool, and remove() took that material away.
// Now each chord carries dev.horizontal = r D^2 / 8 (plus the distance the last vertex moves
// when it is snapped to arc.to, which shifts the last chord by at most that much, plus 1e-9 mm
// for the rounding of the vertices, cos and sin included: errors of order 1e-13 mm), and
// remove() cuts with the tool reduced by it (lowestAt, outer = false), so a chord never removes
// material the real tool leaves; the holder check grows by it. The number and the vertices of
// the chords are unchanged, so every cell is cut no deeper than before.
Status segmentsOf(const Toolpath& tp, double chordTol, const std::vector<HeightMapStock::Deviation>* moveDev,
                  std::vector<Seg>& segs, std::vector<std::size_t>& moveOf, std::vector<bool>& rapid) {
  Vec3 pos = tp.start;
  for (std::size_t mi = 0; mi < tp.moves.size(); ++mi) {
    const Move& m = tp.moves[mi];
    const HeightMapStock::Deviation given = moveDev ? (*moveDev)[mi] : HeightMapStock::Deviation{};
    if (const auto* l = std::get_if<LinearMove>(&m)) {
      segs.push_back({pos, l->to, given});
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
    const double D = std::fabs(th) / n;
    std::vector<Vec3> pts;
    pts.reserve(static_cast<std::size_t>(n) + 1);
    pts.push_back(pos);
    for (int k = 1; k <= n; ++k) {
      const double t = static_cast<double>(k) / n;
      const double ang = th * t;
      const double c = std::cos(ang), sn = std::sin(ang);
      pts.push_back({arc.center.x + s0.x * c - s0.y * sn, arc.center.y + s0.x * sn + s0.y * c,
                     pos.z + (arc.to.z - pos.z) * t});
    }
    const double snap = norm(xy(pts.back()) - xy(arc.to));
    pts.back() = arc.to;
    HeightMapStock::Deviation dev = given;
    dev.horizontal += r * D * D / 8.0 + snap + 1e-9;
    dev.endsOnPath = moveDev == nullptr || given.endsOnPath || (given.horizontal == 0.0 && given.vertical == 0.0);
    for (int k = 1; k <= n; ++k) {
      segs.push_back({pts[static_cast<std::size_t>(k) - 1], pts[static_cast<std::size_t>(k)], dev});
      moveOf.push_back(mi);
      rapid.push_back(arc.type == MoveType::kRapid);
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
  return removeImpl(base, tp, tool, nullptr);
}

Result<RemovalResult> HeightMapStock::removeWithin(SnapshotId base, const Toolpath& tp, const ToolAssembly& tool,
                                                   const std::vector<Deviation>& deviation) {
  if (deviation.size() != tp.moves.size())
    return makeError(ErrorCode::kInvalidArgument, "heightmap: one deviation per move is required");
  for (const Deviation& d : deviation)
    if (!(d.horizontal >= 0.0) || !(d.vertical >= 0.0) || !std::isfinite(d.horizontal) || !std::isfinite(d.vertical))
      return makeError(ErrorCode::kInvalidArgument, "heightmap: deviations must be finite and >= 0");
  return removeImpl(base, tp, tool, &deviation);
}

Result<RemovalResult> HeightMapStock::removeImpl(SnapshotId base, const Toolpath& tp, const ToolAssembly& tool,
                                                 const std::vector<Deviation>* deviation) {
  auto src = find(base);
  if (!src.ok()) return src.error();
  if (tool.cutter.diameter <= 0.0) return makeError(ErrorCode::kInvalidArgument, "heightmap: tool diameter must be > 0");
  std::vector<Seg> segs;
  std::vector<std::size_t> moveOf;
  std::vector<bool> isRapid;
  if (auto st = segmentsOf(tp, resolution_ / 4.0, deviation, segs, moveOf, isRapid); !st.ok()) return st.error();

  auto g = std::make_shared<Grid>(*src.value());
  RemovalResult out;
  const double R = 0.5 * tool.cutter.diameter;
  const double hr = holderRadius(tool);
  const double cutterMinOffset = std::min(0.0, profileOffset(tool.cutter, R));
  std::size_t lastRapidIssue = static_cast<std::size_t>(-1), lastHolderIssue = static_cast<std::size_t>(-1);

  for (std::size_t k = 0; k < segs.size(); ++k) {
    const Seg& s = segs[k];
    const std::size_t mi = moveOf[k];
    // Deviation of the real tool from this segment (0 for straight moves, which then take
    // exactly the steps they took before deviations existed): dh across, dz up or down.
    const double dh = s.dev.horizontal, dz = s.dev.vertical;
    const bool exact = dh == 0.0 && dz == 0.0;
    // Holder check before removal (holder is above the tip by stickOut).
    // Skipped when the holder segment never goes below the stock top: the holder cylinder is
    // flat-bottomed, so lowestAt() >= the segment's lowest z >= top >= every cell height, and
    // no cell could report (same result as visiting them, without the cost).
    // With a deviation the cylinder stands for every real holder position: radius grown by dh,
    // bottom lowered by dz (it contains the real holder at every parameter).
    const double holderLow = std::min(s.a.z, s.b.z) + tool.stickOut - dz;
    if (hr > 0.0 && tool.stickOut > 0.0 && holderLow < g->top) {
      const Seg hs{s.a + Vec3{0, 0, tool.stickOut - dz}, s.b + Vec3{0, 0, tool.stickOut - dz}, {}};
      Cutter holderCyl;
      holderCyl.diameter = 2.0 * (hr + dh);
      forCells(*g, hs, hr + dh, [&](int i, int j) {
        if (lastHolderIssue == mi) return;
        if (g->empty(i, j)) return;
        const double low = lowestAt(hs, g->center(i, j), holderCyl);
        if (low < g->at(i, j) - kEps) {
          out.issues.push_back({StockIssue::Kind::kHolderCollision, mi, s.a});
          lastHolderIssue = mi;
        }
      });
    }
    // A rapid with a deviation: the report uses the outer tool (every real position inside it,
    // lowestAt outer = true, segment lowered by dz), which finds every cell any real position
    // cuts; the removal below uses the inner tool and does not report.
    if (!exact && isRapid[k] && lastRapidIssue != mi &&
        std::min(s.a.z, s.b.z) - dz + cutterMinOffset < g->top) {
      const Seg so{s.a - Vec3{0, 0, dz}, s.b - Vec3{0, 0, dz}, {}};
      forCells(*g, so, R + dh, [&](int i, int j) {
        if (lastRapidIssue == mi || g->empty(i, j)) return;
        if (lowestAt(so, g->center(i, j), tool.cutter, dh, true) < g->at(i, j) - kEps) {
          out.issues.push_back({StockIssue::Kind::kRapidIntoStock, mi, s.b});
          lastRapidIssue = mi;
        }
      });
    }
    // Removal with the inner tool (lowestAt outer = false, segment raised by dz): only what
    // every real tool position cuts. For dh = dz = 0 these are the segment and tool as given.
    // When the segment's end points are on the real path (dev.endsOnPath: arc chord vertices),
    // the full tool standing at each end point is cut too: the real tool is exactly there, so
    // this removes nothing the real tool leaves, and a retract from the end of an arc does not
    // meet a ring of material the inner tool left around its end point.
    const Seg si{s.a + Vec3{0, 0, dz}, s.b + Vec3{0, 0, dz}, {}};
    const bool ends = !exact && s.dev.endsOnPath;
    // Same reasoning for the cutter: every height lowestAt() returns is at least the segment's
    // lowest z plus the profile's lowest offset (0, or the cone's offset at R if negative), so
    // a segment wholly above the stock top neither removes nor reports anything. (The bound
    // and this test use s, not si: s is at or below si, and its end points are the end-point
    // tools' tips, so both stay below everything computed here.)
    if (std::min(s.a.z, s.b.z) + cutterMinOffset >= g->top) continue;
    forCells(*g, si, R, [&](int i, int j) {
      if (g->empty(i, j)) return;  // cut through: nothing left to hit or remove
      double& h = g->at(i, j);
      if (lowestBound(s, g->center(i, j), tool.cutter) >= h) return;  // cannot cut this cell
      double low = lowestAt(si, g->center(i, j), tool.cutter, dh, false);
      if (ends) {
        low = std::min(low, lowestAt(Seg{s.a, s.a, {}}, g->center(i, j), tool.cutter));
        low = std::min(low, lowestAt(Seg{s.b, s.b, {}}, g->center(i, j), tool.cutter));
      }
      if (low < h - kEps) {
        if (exact && isRapid[k] && lastRapidIssue != mi) {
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
  const Seg s{a, b, {}};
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
double lowestHeight(Vec3 a, Vec3 b, Vec2 p, const Cutter& cutter, double dev, bool outer) {
  return lowestAt(Seg{a, b, {}}, p, cutter, dev, outer);
}
double lowestHeightBound(Vec3 a, Vec3 b, Vec2 p, const Cutter& cutter) { return lowestBound(Seg{a, b, {}}, p, cutter); }
}  // namespace detail

}  // namespace cam::stock
