// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
#include "engine/adapters/clipper2/clipper2_region2d_ops.h"

#include <algorithm>
#include <cmath>
#include <exception>
#include <string>
#include <utility>
#include <variant>

#include "clipper2/clipper.h"
#include "engine/types/units.h"

namespace cam::adapters {
namespace {

namespace c2 = Clipper2Lib;

constexpr double kChordFraction = 0.4;  // share of tolerance() for input arc chords
constexpr double kJoinFraction = 0.4;   // share of tolerance() for round joins
constexpr double kMiterLimit = 2.0;

class Converter {
 public:
  explicit Converter(double sagitta) : sagitta_(sagitta) {}

  // Appends the integer path for `loop`. Each segment contributes its start point and, for
  // arcs, the interior chord points; the end point is the next segment's start.
  Result<bool> addLoop(const Loop2D& loop, c2::Paths64& out) const {
    c2::Path64 path;
    for (const CurveSeg2& seg : loop.segs) {
      if (const auto* line = std::get_if<LineSeg2>(&seg)) {
        auto p = toPoint(line->start);
        if (!p.ok()) return p.error();
        path.push_back(p.value());
        continue;
      }
      const ArcSeg2& arc = std::get<ArcSeg2>(seg);
      auto p = toPoint(arc.start);
      if (!p.ok()) return p.error();
      path.push_back(p.value());
      const double r = radius(arc);
      if (!std::isfinite(r)) return makeError(ErrorCode::kInvalidArgument, "clipper2: non-finite arc");
      const double sw = sweep(arc);
      const int n = chordCount(r, sw);
      const Vec2 d = arc.start - arc.center;
      for (int k = 1; k < n; ++k) {
        const double th = sw * static_cast<double>(k) / static_cast<double>(n);
        const double c = std::cos(th), s = std::sin(th);
        auto q = toPoint(arc.center + Vec2{d.x * c - d.y * s, d.x * s + d.y * c});
        if (!q.ok()) return q.error();
        path.push_back(q.value());
      }
    }
    if (!path.empty()) out.push_back(std::move(path));
    return true;
  }

  Result<c2::Paths64> toPaths(const Region2D& region) const {
    c2::Paths64 paths;
    for (const Loop2D& loop : region.loops) {
      auto r = addLoop(loop, paths);
      if (!r.ok()) return r.error();
    }
    return paths;
  }

 private:
  // Chords per arc so the sagitta r * (1 - cos(step / 2)) stays <= sagitta_.
  int chordCount(double r, double sw) const {
    const double a = std::fabs(sw);
    if (r <= sagitta_) return std::max(1, static_cast<int>(std::ceil(a / (kTwoPi / 3.0))));
    const double step = 2.0 * std::acos(1.0 - sagitta_ / r);
    const double n = std::ceil(a / step);
    const int minN = a > kPi ? 3 : 1;  // a full circle needs a real polygon
    return std::max(minN, static_cast<int>(std::min(n, 1e7)));
  }

  static Result<c2::Point64> toPoint(Vec2 v) {
    if (!std::isfinite(v.x) || !std::isfinite(v.y) ||
        std::fabs(v.x) > Clipper2Region2DOps::kMaxCoordinate ||
        std::fabs(v.y) > Clipper2Region2DOps::kMaxCoordinate) {
      return makeError(ErrorCode::kInvalidArgument, "clipper2: coordinate not finite or out of range");
    }
    return c2::Point64(static_cast<int64_t>(std::llround(v.x * Clipper2Region2DOps::kScale)),
                       static_cast<int64_t>(std::llround(v.y * Clipper2Region2DOps::kScale)));
  }

  double sagitta_;
};

Loop2D toLoop(const c2::Path64& path) {
  Loop2D loop;
  loop.segs.reserve(path.size());
  const double inv = 1.0 / Clipper2Region2DOps::kScale;
  for (size_t i = 0; i < path.size(); ++i) {
    const c2::Point64& a = path[i];
    const c2::Point64& b = path[(i + 1) % path.size()];
    loop.segs.push_back(LineSeg2{{static_cast<double>(a.x) * inv, static_cast<double>(a.y) * inv},
                                 {static_cast<double>(b.x) * inv, static_cast<double>(b.y) * inv}});
  }
  return loop;
}

// Depth-first walk: outer, its holes, then islands inside each hole.
void appendOuter(const c2::PolyPath64& outer, Region2D& out) {
  if (outer.Polygon().size() < 3) return;
  Loop2D loop = toLoop(outer.Polygon());
  if (!isCounterClockwise(loop)) loop = reversed(loop);
  out.loops.push_back(std::move(loop));
  for (size_t i = 0; i < outer.Count(); ++i) {
    const c2::PolyPath64& hole = *outer.Child(i);
    if (hole.Polygon().size() < 3) continue;
    Loop2D h = toLoop(hole.Polygon());
    if (isCounterClockwise(h)) h = reversed(h);
    out.loops.push_back(std::move(h));
  }
  for (size_t i = 0; i < outer.Count(); ++i) {
    const c2::PolyPath64& hole = *outer.Child(i);
    for (size_t j = 0; j < hole.Count(); ++j) appendOuter(*hole.Child(j), out);
  }
}

Region2D toRegion(const c2::PolyTree64& tree) {
  Region2D out;
  for (size_t i = 0; i < tree.Count(); ++i) appendOuter(*tree.Child(i), out);
  return out;
}

Error libraryError(const char* what) {
  return makeError(ErrorCode::kGeometry, std::string("clipper2: ") + what);
}

Result<Region2D> boolean(const Converter& conv, c2::ClipType type, const Region2D& a,
                         const Region2D& b) {
  auto pa = conv.toPaths(a);
  if (!pa.ok()) return pa.error();
  auto pb = conv.toPaths(b);
  if (!pb.ok()) return pb.error();
  try {
    c2::Clipper64 clipper;
    clipper.AddSubject(pa.value());
    clipper.AddClip(pb.value());
    c2::PolyTree64 tree;
    if (!clipper.Execute(type, c2::FillRule::Positive, tree)) return libraryError("boolean failed");
    return toRegion(tree);
  } catch (const std::exception& e) {
    return libraryError(e.what());
  } catch (...) {
    return libraryError("unknown exception");
  }
}

c2::JoinType toClipper(JoinType join) {
  switch (join) {
    case JoinType::kRound: return c2::JoinType::Round;
    case JoinType::kMiter: return c2::JoinType::Miter;
    case JoinType::kSquare: return c2::JoinType::Square;
  }
  return c2::JoinType::Round;
}

}  // namespace

Clipper2Region2DOps::Clipper2Region2DOps(double tolerance)
    : tolerance_(std::isfinite(tolerance) ? std::max(tolerance, kMinTolerance) : kMinTolerance) {}

Result<Region2D> Clipper2Region2DOps::offset(const Region2D& region, double delta,
                                             JoinType join) const {
  if (!std::isfinite(delta) || std::fabs(delta) > kMaxCoordinate)
    return makeError(ErrorCode::kInvalidArgument, "clipper2: offset distance not finite or out of range");
  const Converter conv(kChordFraction * tolerance_);
  auto paths = conv.toPaths(region);
  if (!paths.ok()) return paths.error();
  try {
    // Normalize first (resolves self-intersections and overlaps under the Positive rule) so
    // the offsetter sees clean, consistently oriented polygons.
    c2::Clipper64 clipper;
    clipper.AddSubject(paths.value());
    c2::Paths64 clean;
    if (!clipper.Execute(c2::ClipType::Union, c2::FillRule::Positive, clean))
      return libraryError("normalizing union failed");
    c2::PolyTree64 tree;
    if (delta == 0.0) {
      c2::Clipper64 again;
      again.AddSubject(clean);
      if (!again.Execute(c2::ClipType::Union, c2::FillRule::Positive, tree))
        return libraryError("union failed");
      return toRegion(tree);
    }
    c2::ClipperOffset off(kMiterLimit, kJoinFraction * tolerance_ * kScale);
    off.AddPaths(clean, toClipper(join), c2::EndType::Polygon);
    off.Execute(delta * kScale, tree);
    if (off.ErrorCode() != 0) return libraryError("offset failed");
    return toRegion(tree);
  } catch (const std::exception& e) {
    return libraryError(e.what());
  } catch (...) {
    return libraryError("unknown exception");
  }
}

Result<Region2D> Clipper2Region2DOps::unite(const Region2D& a, const Region2D& b) const {
  return boolean(Converter(kChordFraction * tolerance_), c2::ClipType::Union, a, b);
}

Result<Region2D> Clipper2Region2DOps::subtract(const Region2D& a, const Region2D& b) const {
  return boolean(Converter(kChordFraction * tolerance_), c2::ClipType::Difference, a, b);
}

Result<Region2D> Clipper2Region2DOps::intersect(const Region2D& a, const Region2D& b) const {
  return boolean(Converter(kChordFraction * tolerance_), c2::ClipType::Intersection, a, b);
}

std::unique_ptr<Region2DOps> makeClipper2Ops(double tolerance) {
  return std::make_unique<Clipper2Region2DOps>(tolerance);
}

}  // namespace cam::adapters
