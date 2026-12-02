// Arc test ported from libarea, https://github.com/Heeks/libarea, Curve.cpp
// (CCurve::CheckForArc and CCurve::FitArcs), commit 2752cd989f53e9e2f52663e731ebfdf3bff2ebe8.
// Copyright 2011 Dan Heeks. BSD-3-Clause; the license text is at the end of this file.
//
// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
//
// What is kept from libarea: the candidate circle passes through the run's first, middle and
// last points; every point must lie on it, every chord must stay close to it, the swept angle
// must be monotone, and the sweep is bounded (libarea: about 180 degrees). What is new: one
// tolerance for points and chords (chord sag plus point offset), radius bounds, helical Z, lines preferred whenever they
// fit, and a doubling-plus-bisection search for the longest run instead of growing it one
// point at a time.
#include "engine/geometry/arcs/arc_fit.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <string>
#include <utility>

namespace cam::geometry {
namespace {

double distanceToSegment(Vec3 p, Vec3 a, Vec3 b) {
  const Vec3 d = b - a;
  const double l2 = dot(d, d);
  const double t = l2 > 0.0 ? std::clamp(dot(p - a, d) / l2, 0.0, 1.0) : 0.0;
  return distance(p, a + d * t);
}

bool finite(Vec3 p) { return std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z); }

Status validate(const ArcFitOptions& o) {
  if (!(o.tolerance > 0.0) || !std::isfinite(o.tolerance))
    return makeError(ErrorCode::kInvalidArgument, "arc fit: tolerance must be positive");
  if (!(o.maxSweep > 0.0 && o.maxSweep < kTwoPi))
    return makeError(ErrorCode::kInvalidArgument, "arc fit: maxSweep must be in (0, 2 pi)");
  if (!(o.minRadius >= 0.0) || !std::isfinite(o.minRadius) || !(o.maxRadius > o.minRadius))
    return makeError(ErrorCode::kInvalidArgument,
                     "arc fit: need 0 <= minRadius < maxRadius");
  return Status();
}

// Input points without consecutive duplicates.
Result<std::vector<Vec3>> cleaned(std::span<const Vec3> points) {
  std::vector<Vec3> out;
  out.reserve(points.size());
  for (std::size_t k = 0; k < points.size(); ++k) {
    if (!finite(points[k]))
      return makeError(ErrorCode::kInvalidArgument,
                       "arc fit: point " + std::to_string(k) + " is not finite");
    if (out.empty() || distance(out.back(), points[k]) > kLengthEps) out.push_back(points[k]);
  }
  return out;
}

struct Piece {
  std::size_t end = 0;  // index of the last point covered
  bool arc = false;
  Vec2 center;
  bool ccw = true;
};

class Fitter {
 public:
  Fitter(const std::vector<Vec3>& p, const ArcFitOptions& o) : p_(p), o_(o), along_(p.size()) {
    for (std::size_t k = 1; k < p_.size(); ++k)
      along_[k] = along_[k - 1] + distance(xy(p_[k - 1]), xy(p_[k]));
  }

  // The longest run from i that one line or one arc covers. Runs that fit are not strictly
  // nested (a longer run can fit where a shorter one does not), so this finds a local
  // maximum; it is deterministic and never worse than a single chord.
  Piece longestFrom(std::size_t i) const {
    const std::size_t last = p_.size() - 1;
    auto fits = [&](std::size_t j) { return lineFits(i, j) || arcFits(i, j, nullptr); };
    std::size_t lo = i + 1;  // a single chord always fits
    std::size_t hi = 0;
    while (lo < last) {
      const std::size_t cand = std::min(last, i + 2 * (lo - i));
      if (fits(cand)) {
        lo = cand;
      } else {
        hi = cand;
        break;
      }
    }
    if (hi != 0) {
      while (hi - lo > 1) {
        const std::size_t mid = lo + (hi - lo) / 2;
        if (fits(mid)) lo = mid;
        else hi = mid;
      }
    }
    Piece piece;
    piece.end = lo;
    if (!lineFits(i, lo)) piece.arc = arcFits(i, lo, &piece);
    return piece;
  }

 private:
  bool lineFits(std::size_t i, std::size_t j) const {
    for (std::size_t k = i + 1; k < j; ++k)
      if (distanceToSegment(p_[k], p_[i], p_[j]) > o_.tolerance) return false;
    return true;
  }

  // The point between i and j closest to half the run's XY length.
  std::size_t middle(std::size_t i, std::size_t j) const {
    const double half = 0.5 * (along_[i] + along_[j]);
    auto it = std::lower_bound(along_.begin() + static_cast<std::ptrdiff_t>(i),
                               along_.begin() + static_cast<std::ptrdiff_t>(j), half);
    std::size_t m = static_cast<std::size_t>(it - along_.begin());
    if (m > i + 1 && half - along_[m - 1] < along_[m] - half) --m;
    return std::clamp(m, i + 1, j - 1);
  }

  bool arcFits(std::size_t i, std::size_t j, Piece* out) const {
    if (j < i + 2) return false;
    const Vec2 a = xy(p_[i]), b = xy(p_[middle(i, j)]), e = xy(p_[j]);
    if (distance(a, e) <= o_.tolerance) return false;  // closed or nearly closed: not one arc
    // Circumcenter of a, b, e, relative to a.
    const Vec2 ab = b - a, ae = e - a;
    const double ab2 = dot(ab, ab), ae2 = dot(ae, ae);
    const double det = 2.0 * cross(ab, ae);
    if (std::fabs(det) <= 1e-12 * std::max(ab2, ae2)) return false;  // collinear
    const Vec2 c = a + Vec2{ae.y * ab2 - ab.y * ae2, ab.x * ae2 - ae.x * ab2} / det;
    const bool ccw = det > 0.0;
    const double r = distance(a, c);
    if (r < o_.minRadius || r > o_.maxRadius) return false;

    // Swept angle from a, measured in the arc's direction, in [0, 2π).
    const Vec2 s = a - c;
    auto angle = [&](Vec2 q) {
      const Vec2 v = q - c;
      double t = std::atan2(cross(s, v), dot(s, v));
      if (!ccw) t = -t;
      return t < 0.0 ? t + kTwoPi : t;
    };
    const double total = angle(e);
    if (!(total > 0.0) || total > o_.maxSweep) return false;

    const double z0 = p_[i].z, dz = p_[j].z - p_[i].z;
    double prev = 0.0;
    double prevOff = 0.0;  // the run's first point is on the circle
    for (std::size_t k = i + 1; k <= j; ++k) {
      const double t = k == j ? total : angle(xy(p_[k]));
      const double step = t - prev;
      if (step < 0.0 || step > kPi) return false;  // not monotone along the arc
      const double radial = std::fabs(distance(xy(p_[k]), c) - r);
      const double vertical = p_[k].z - (z0 + dz * (t / total));
      const double off = std::hypot(radial, vertical);
      if (off > o_.tolerance) return false;
      // The arc between two points is within its sagitta of the chord through their
      // projections, and the real chord is offset from that by at most the larger offset.
      if (r * (1.0 - std::cos(0.5 * step)) + std::max(off, prevOff) > o_.tolerance) return false;
      prev = t;
      prevOff = off;
    }
    if (out) {
      out->center = c;
      out->ccw = ccw;
    }
    return true;
  }

  const std::vector<Vec3>& p_;
  const ArcFitOptions& o_;
  std::vector<double> along_;  // cumulative XY length
};

Result<std::vector<Piece>> fitPieces(std::span<const Vec3> points, const ArcFitOptions& options,
                                     std::vector<Vec3>& clean) {
  if (Status st = validate(options); !st.ok()) return st.error();
  auto c = cleaned(points);
  if (!c.ok()) return c.error();
  clean = std::move(c).value();
  std::vector<Piece> pieces;
  if (clean.size() < 2) return pieces;
  const Fitter fitter(clean, options);
  for (std::size_t i = 0; i + 1 < clean.size();) {
    pieces.push_back(fitter.longestFrom(i));
    i = pieces.back().end;
  }
  return pieces;
}

template <class P>
std::vector<P> douglasPeucker(std::span<const P> points, double tolerance, Vec3 (*lift)(P)) {
  const std::size_t n = points.size();
  if (n <= 2) return std::vector<P>(points.begin(), points.end());
  std::vector<bool> keep(n, false);
  keep[0] = keep[n - 1] = true;
  std::vector<std::pair<std::size_t, std::size_t>> stack{{0, n - 1}};
  while (!stack.empty()) {
    const auto [a, b] = stack.back();
    stack.pop_back();
    double worst = -1.0;
    std::size_t at = a;
    for (std::size_t k = a + 1; k < b; ++k) {
      const double d = distanceToSegment(lift(points[k]), lift(points[a]), lift(points[b]));
      if (d > worst) {
        worst = d;
        at = k;
      }
    }
    if (worst > tolerance) {
      keep[at] = true;
      stack.push_back({at, b});
      stack.push_back({a, at});
    }
  }
  std::vector<P> out;
  for (std::size_t k = 0; k < n; ++k)
    if (keep[k]) out.push_back(points[k]);
  return out;
}

Vec3 lift2(Vec2 p) { return {p.x, p.y, 0.0}; }
Vec3 lift3(Vec3 p) { return p; }

}  // namespace

Result<std::vector<CurveSeg2>> fitArcs(std::span<const Vec2> points, const ArcFitOptions& options) {
  std::vector<Vec3> lifted;
  lifted.reserve(points.size());
  for (Vec2 p : points) lifted.push_back(lift2(p));
  std::vector<Vec3> clean;
  auto pieces = fitPieces(lifted, options, clean);
  if (!pieces.ok()) return pieces.error();
  std::vector<CurveSeg2> out;
  out.reserve(pieces->size());
  std::size_t i = 0;
  for (const Piece& piece : *pieces) {
    const Vec2 a = xy(clean[i]), b = xy(clean[piece.end]);
    if (piece.arc) out.push_back(ArcSeg2{a, b, piece.center, piece.ccw});
    else out.push_back(LineSeg2{a, b});
    i = piece.end;
  }
  return out;
}

Result<std::vector<Move>> fitMoves(std::span<const Vec3> points, const ArcFitOptions& options,
                                   double feed, MoveType type) {
  std::vector<Vec3> clean;
  auto pieces = fitPieces(points, options, clean);
  if (!pieces.ok()) return pieces.error();
  std::vector<Move> out;
  out.reserve(pieces->size());
  std::size_t i = 0;
  for (const Piece& piece : *pieces) {
    const Vec3 to = clean[piece.end];
    if (piece.arc) {
      ArcMove m;
      m.to = to;
      m.center = {piece.center.x, piece.center.y, clean[i].z};
      m.plane = Plane::kXY;
      m.ccw = piece.ccw;
      m.feed = feed;
      m.type = type;
      out.push_back(m);
    } else {
      out.push_back(LinearMove{to, feed, type});
    }
    i = piece.end;
  }
  return out;
}

std::vector<Vec2> simplifyPolyline(std::span<const Vec2> points, double tolerance) {
  return douglasPeucker<Vec2>(points, tolerance, &lift2);
}

std::vector<Vec3> simplifyPolyline(std::span<const Vec3> points, double tolerance) {
  return douglasPeucker<Vec3>(points, tolerance, &lift3);
}

}  // namespace cam::geometry

// libarea license (BSD-3-Clause), for the ported arc test above:
//
// Copyright 2008-2014 Dan Heeks <danheeks@gmail.com>
//
// Redistribution and use in source and binary forms, with or without modification, are
// permitted provided that the following conditions are met:
//
//  * Redistributions of source code must retain the above copyright notice, this list of
//    conditions and the following disclaimer.
//  * Redistributions in binary form must reproduce the above copyright notice, this list of
//    conditions and the following disclaimer in the documentation and/or other materials
//    provided with the distribution.
//  * Neither the name of the HeeksCAD nor the names of its contributors may be used to
//    endorse or promote products derived from this software without specific prior written
//    permission.
//
// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS" AND ANY EXPRESS
// OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED WARRANTIES OF
// MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
// COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL,
// EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
// SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION)
// HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR
// TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF THIS
// SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
