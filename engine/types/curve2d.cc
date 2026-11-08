// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
#include "engine/types/curve2d.h"

#include <cmath>

namespace cam {
namespace {
template <class... Ts> struct Overloaded : Ts... { using Ts::operator()...; };
template <class... Ts> Overloaded(Ts...) -> Overloaded<Ts...>;
}  // namespace

Vec2 startPoint(const CurveSeg2& s) {
  return std::visit([](const auto& seg) { return seg.start; }, s);
}
Vec2 endPoint(const CurveSeg2& s) {
  return std::visit([](const auto& seg) { return seg.end; }, s);
}

double radius(const ArcSeg2& a) { return distance(a.start, a.center); }

double sweep(const ArcSeg2& a, double tol) {
  const Vec2 s = a.start - a.center;
  const Vec2 e = a.end - a.center;
  if (distance(a.start, a.end) <= tol) return a.ccw ? kTwoPi : -kTwoPi;
  double ang = std::atan2(cross(s, e), dot(s, e));  // (-π, π]
  if (a.ccw) {
    if (ang <= 0.0) ang += kTwoPi;
  } else {
    if (ang >= 0.0) ang -= kTwoPi;
  }
  return ang;
}

double length(const CurveSeg2& s) {
  return std::visit(Overloaded{
                        [](const LineSeg2& l) { return distance(l.start, l.end); },
                        [](const ArcSeg2& a) { return radius(a) * std::fabs(sweep(a)); },
                    },
                    s);
}

Vec2 pointAt(const CurveSeg2& s, double t) {
  return std::visit(Overloaded{
                        [t](const LineSeg2& l) { return l.start + (l.end - l.start) * t; },
                        [t](const ArcSeg2& a) {
                          const Vec2 d = a.start - a.center;
                          const double th = sweep(a) * t;
                          const double c = std::cos(th), sn = std::sin(th);
                          return a.center + Vec2{d.x * c - d.y * sn, d.x * sn + d.y * c};
                        },
                    },
                    s);
}

CurveSeg2 reversed(const CurveSeg2& s) {
  return std::visit(Overloaded{
                        [](const LineSeg2& l) -> CurveSeg2 { return LineSeg2{l.end, l.start}; },
                        [](const ArcSeg2& a) -> CurveSeg2 {
                          return ArcSeg2{a.end, a.start, a.center, !a.ccw};
                        },
                    },
                    s);
}

Box2 bounds(const CurveSeg2& s) {
  Box2 b;
  b.expand(startPoint(s));
  b.expand(endPoint(s));
  if (const auto* a = std::get_if<ArcSeg2>(&s)) {
    const double r = radius(*a);
    const double s0 = std::atan2(a->start.y - a->center.y, a->start.x - a->center.x);
    const double sw = sweep(*a);
    // Check the four axis-extreme angles 0, π/2, π, 3π/2.
    for (int k = 0; k < 4; ++k) {
      const double target = k * kPi / 2.0;
      double delta = target - s0;  // angle from start to target in sweep direction
      if (sw > 0) {
        delta = std::fmod(delta, kTwoPi);
        if (delta < 0) delta += kTwoPi;
        if (delta <= sw) b.expand(a->center + Vec2{r * std::cos(target), r * std::sin(target)});
      } else {
        delta = std::fmod(-delta, kTwoPi);
        if (delta < 0) delta += kTwoPi;
        if (delta <= -sw) b.expand(a->center + Vec2{r * std::cos(target), r * std::sin(target)});
      }
    }
  }
  return b;
}

}  // namespace cam
