// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
#include "engine/types/region2d.h"

#include <cmath>

namespace cam {

double signedArea(const Loop2D& loop) {
  double a = 0.0;
  for (const auto& s : loop.segs) {
    const Vec2 p = startPoint(s);
    const Vec2 q = endPoint(s);
    a += 0.5 * cross(p, q);  // shoelace term for the chord
    if (const auto* arc = std::get_if<ArcSeg2>(&s)) {
      const double r = radius(*arc);
      const double th = sweep(*arc);
      a += 0.5 * r * r * (th - std::sin(th));  // circular segment between chord and arc
    }
  }
  return a;
}

double area(const Region2D& region) {
  double a = 0.0;
  for (const auto& l : region.loops) a += signedArea(l);
  return a;
}

bool isClosed(const Loop2D& loop, double tol) {
  if (loop.segs.empty()) return false;
  for (size_t i = 0; i < loop.segs.size(); ++i) {
    const auto& cur = loop.segs[i];
    const auto& next = loop.segs[(i + 1) % loop.segs.size()];
    if (distance(endPoint(cur), startPoint(next)) > tol) return false;
  }
  return true;
}

bool isCounterClockwise(const Loop2D& loop) { return signedArea(loop) > 0.0; }

Loop2D reversed(const Loop2D& loop) {
  Loop2D out;
  out.segs.reserve(loop.segs.size());
  for (auto it = loop.segs.rbegin(); it != loop.segs.rend(); ++it) out.segs.push_back(reversed(*it));
  return out;
}

Box2 bounds(const Loop2D& loop) {
  Box2 b;
  for (const auto& s : loop.segs) b.expand(bounds(s));
  return b;
}

Box2 bounds(const Region2D& region) {
  Box2 b;
  for (const auto& l : region.loops) b.expand(bounds(l));
  return b;
}

double perimeter(const Loop2D& loop) {
  double p = 0.0;
  for (const auto& s : loop.segs) p += length(s);
  return p;
}

Loop2D makeRectangle(Vec2 min, Vec2 max) {
  const Vec2 a{min.x, min.y}, b{max.x, min.y}, c{max.x, max.y}, d{min.x, max.y};
  return Loop2D{{LineSeg2{a, b}, LineSeg2{b, c}, LineSeg2{c, d}, LineSeg2{d, a}}};
}

Loop2D makeCircle(Vec2 center, double r) {
  const Vec2 p = center + Vec2{r, 0.0};
  return Loop2D{{ArcSeg2{p, p, center, true}}};
}

Loop2D makeRoundedRectangle(Vec2 min, Vec2 max, double r) {
  if (r <= 0.0) return makeRectangle(min, max);
  Loop2D l;
  // Counter-clockwise starting on the bottom edge.
  l.segs.push_back(LineSeg2{{min.x + r, min.y}, {max.x - r, min.y}});
  l.segs.push_back(ArcSeg2{{max.x - r, min.y}, {max.x, min.y + r}, {max.x - r, min.y + r}, true});
  l.segs.push_back(LineSeg2{{max.x, min.y + r}, {max.x, max.y - r}});
  l.segs.push_back(ArcSeg2{{max.x, max.y - r}, {max.x - r, max.y}, {max.x - r, max.y - r}, true});
  l.segs.push_back(LineSeg2{{max.x - r, max.y}, {min.x + r, max.y}});
  l.segs.push_back(ArcSeg2{{min.x + r, max.y}, {min.x, max.y - r}, {min.x + r, max.y - r}, true});
  l.segs.push_back(LineSeg2{{min.x, max.y - r}, {min.x, min.y + r}});
  l.segs.push_back(ArcSeg2{{min.x, min.y + r}, {min.x + r, min.y}, {min.x + r, min.y + r}, true});
  // Drop zero-length lines when r equals half a side.
  Loop2D out;
  for (auto& s : l.segs) {
    if (std::holds_alternative<LineSeg2>(s) && length(s) <= 1e-12) continue;
    out.segs.push_back(s);
  }
  return out;
}

}  // namespace cam
