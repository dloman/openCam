// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
#include "engine/fakes/fake_region2d_ops.h"

#include <cmath>
#include <optional>

#include "engine/types/units.h"

namespace cam::fakes {
namespace {

constexpr double kEps = 1e-9;

enum class Kind { kRect, kCircle, kRoundedRect };

struct Shape {
  Kind kind;
  Vec2 min, max;      // bounds (rect, rounded rect)
  Vec2 center;        // circle
  double r = 0.0;     // circle radius or corner radius
  bool ccw = true;    // orientation of the source loop
};

std::optional<Shape> classify(const Loop2D& loop) {
  if (!isClosed(loop)) return std::nullopt;
  const double a = signedArea(loop);
  const bool ccw = a > 0.0;
  if (loop.segs.size() == 1) {
    if (const auto* arc = std::get_if<ArcSeg2>(&loop.segs[0])) {
      if (distance(arc->start, arc->end) <= kEps)
        return Shape{Kind::kCircle, {}, {}, arc->center, radius(*arc), ccw};
    }
    return std::nullopt;
  }
  const Box2 b = bounds(loop);
  const Vec2 sz = b.size();
  bool allLinesAxis = true;
  int arcs = 0;
  double r = -1.0;
  for (const auto& s : loop.segs) {
    if (const auto* l = std::get_if<LineSeg2>(&s)) {
      if (std::fabs(l->start.x - l->end.x) > kEps && std::fabs(l->start.y - l->end.y) > kEps)
        allLinesAxis = false;
    } else {
      const auto& arc = std::get<ArcSeg2>(s);
      if (std::fabs(std::fabs(sweep(arc)) - kPi / 2) > 1e-9) return std::nullopt;
      const double ar = radius(arc);
      if (r >= 0.0 && std::fabs(ar - r) > kEps) return std::nullopt;
      r = ar;
      ++arcs;
    }
  }
  if (!allLinesAxis) return std::nullopt;
  if (arcs == 0 && loop.segs.size() == 4 && std::fabs(std::fabs(a) - sz.x * sz.y) <= 1e-7)
    return Shape{Kind::kRect, b.min, b.max, {}, 0.0, ccw};
  if (arcs == 4 && std::fabs(std::fabs(a) - (sz.x * sz.y - (4.0 - kPi) * r * r)) <= 1e-7)
    return Shape{Kind::kRoundedRect, b.min, b.max, {}, r, ccw};
  return std::nullopt;
}

Box2 shapeBounds(const Shape& s) {
  if (s.kind == Kind::kCircle) return Box2{s.center - Vec2{s.r, s.r}, s.center + Vec2{s.r, s.r}};
  return Box2{s.min, s.max};
}

Loop2D toLoop(const Shape& s) {
  Loop2D l;
  switch (s.kind) {
    case Kind::kRect: l = makeRectangle(s.min, s.max); break;
    case Kind::kCircle: l = makeCircle(s.center, s.r); break;
    case Kind::kRoundedRect: l = makeRoundedRectangle(s.min, s.max, s.r); break;
  }
  return s.ccw ? l : reversed(l);
}

// Grow (d > 0) or shrink (d < 0) a convex shape. nullopt = vanished.
Result<std::optional<Shape>> grow(const Shape& s, double d, JoinType join) {
  Shape out = s;
  if (s.kind == Kind::kCircle) {
    out.r = s.r + d;
    if (out.r <= kEps) return std::optional<Shape>{};
    return std::optional<Shape>{out};
  }
  out.min = s.min - Vec2{d, d};
  out.max = s.max + Vec2{d, d};
  if (out.max.x - out.min.x <= kEps || out.max.y - out.min.y <= kEps) return std::optional<Shape>{};
  if (d >= 0.0) {
    if (s.kind == Kind::kRect && join == JoinType::kMiter) return std::optional<Shape>{out};
    if (join != JoinType::kRound)
      return makeError(ErrorCode::kUnsupported, "fake offset: grow supports round joins (miter for rectangles)");
    out.kind = Kind::kRoundedRect;
    out.r = s.r + d;
  } else if (s.kind == Kind::kRoundedRect) {
    out.r = std::max(0.0, s.r + d);
    if (out.r <= kEps) { out.kind = Kind::kRect; out.r = 0.0; }
  }
  if (out.kind == Kind::kRoundedRect) {
    const double half = 0.5 * std::min(out.max.x - out.min.x, out.max.y - out.min.y);
    if (out.r > half + kEps) return makeError(ErrorCode::kUnsupported, "fake offset: corner radius exceeds half side");
  }
  return std::optional<Shape>{out};
}

struct Component {
  Shape outer;
  std::vector<Shape> holes;
};

Result<std::vector<Component>> decompose(const Region2D& region) {
  std::vector<Shape> outers, holes;
  for (const auto& l : region.loops) {
    auto s = classify(l);
    if (!s) return makeError(ErrorCode::kUnsupported, "fake region ops: unsupported loop shape");
    (s->ccw ? outers : holes).push_back(*s);
  }
  std::vector<Component> comps;
  for (const auto& o : outers) comps.push_back({o, {}});
  for (const auto& h : holes) {
    bool placed = false;
    for (auto& c : comps) {
      if (shapeBounds(c.outer).contains(shapeBounds(h), kEps)) { c.holes.push_back(h); placed = true; break; }
    }
    if (!placed) return makeError(ErrorCode::kUnsupported, "fake region ops: hole outside every outer loop");
  }
  return comps;
}

Region2D compose(const std::vector<Component>& comps) {
  Region2D r;
  for (const auto& c : comps) {
    r.loops.push_back(toLoop(c.outer));
    for (const auto& h : c.holes) r.loops.push_back(toLoop(h));
  }
  return r;
}

bool strictlyInside(const Box2& inner, const Box2& outer) {
  return inner.min.x > outer.min.x + kEps && inner.min.y > outer.min.y + kEps &&
         inner.max.x < outer.max.x - kEps && inner.max.y < outer.max.y - kEps;
}

bool disjoint(const Box2& a, const Box2& b) { return !a.overlaps(b, kEps); }

// Index of the component of `comps` that fully contains single-loop shape `s` in its material
// (outer must be a rectangle so its bounds are exact; s must avoid every hole).
std::optional<std::size_t> containingComponent(const std::vector<Component>& comps, const Shape& s) {
  const Box2 sb = shapeBounds(s);
  for (std::size_t i = 0; i < comps.size(); ++i) {
    const auto& c = comps[i];
    if (c.outer.kind != Kind::kRect || !strictlyInside(sb, shapeBounds(c.outer))) continue;
    bool clear = true;
    for (const auto& h : c.holes) clear = clear && disjoint(sb, shapeBounds(h));
    if (clear) return i;
  }
  return std::nullopt;
}

Box2 regionBounds(const std::vector<Component>& comps) {
  Box2 b;
  for (const auto& c : comps) b.expand(shapeBounds(c.outer));
  return b;
}

}  // namespace

Result<Region2D> FakeRegion2DOps::offset(const Region2D& region, double delta, JoinType join) const {
  auto comps = decompose(region);
  if (!comps.ok()) return comps.error();
  std::vector<Component> out;
  for (const auto& c : comps.value()) {
    auto o = grow(c.outer, delta, join);
    if (!o.ok()) return o.error();
    if (!o.value()) continue;  // outer vanished, holes go with it
    Component nc{*o.value(), {}};
    for (const auto& h : c.holes) {
      // Material grows -> hole shrinks, and vice versa (round join for the hole's growth).
      auto hh = grow(h, -delta, delta < 0 ? JoinType::kRound : join);
      if (!hh.ok()) return hh.error();
      if (!hh.value()) continue;
      if (!strictlyInside(shapeBounds(*hh.value()), shapeBounds(nc.outer)))
        return makeError(ErrorCode::kUnsupported, "fake offset: hole reaches outer boundary");
      for (const auto& other : nc.holes)
        if (!disjoint(shapeBounds(other), shapeBounds(*hh.value())))
          return makeError(ErrorCode::kUnsupported, "fake offset: holes interact");
      nc.holes.push_back(*hh.value());
    }
    out.push_back(nc);
  }
  for (std::size_t i = 0; i < out.size(); ++i)
    for (std::size_t j = i + 1; j < out.size(); ++j)
      if (!disjoint(shapeBounds(out[i].outer), shapeBounds(out[j].outer)))
        return makeError(ErrorCode::kUnsupported, "fake offset: components interact");
  return compose(out);
}

Result<Region2D> FakeRegion2DOps::unite(const Region2D& a, const Region2D& b) const {
  auto ca = decompose(a), cb = decompose(b);
  if (!ca.ok()) return ca.error();
  if (!cb.ok()) return cb.error();
  if (cb.value().empty()) return compose(ca.value());
  if (ca.value().empty()) return compose(cb.value());
  if (disjoint(regionBounds(ca.value()), regionBounds(cb.value()))) {
    auto all = ca.value();
    all.insert(all.end(), cb.value().begin(), cb.value().end());
    return compose(all);
  }
  if (cb.value().size() == 1 && cb.value()[0].holes.empty() &&
      containingComponent(ca.value(), cb.value()[0].outer))
    return compose(ca.value());
  return makeError(ErrorCode::kUnsupported, "fake unite: operands overlap in an unsupported way");
}

Result<Region2D> FakeRegion2DOps::subtract(const Region2D& a, const Region2D& b) const {
  auto ca = decompose(a), cb = decompose(b);
  if (!ca.ok()) return ca.error();
  if (!cb.ok()) return cb.error();
  if (cb.value().empty() || ca.value().empty()) return compose(ca.value());
  if (disjoint(regionBounds(ca.value()), regionBounds(cb.value()))) return compose(ca.value());
  if (cb.value().size() == 1 && cb.value()[0].holes.empty()) {
    Shape s = cb.value()[0].outer;
    if (auto i = containingComponent(ca.value(), s)) {
      auto out = ca.value();
      s.ccw = false;
      out[*i].holes.push_back(s);
      return compose(out);
    }
  }
  return makeError(ErrorCode::kUnsupported, "fake subtract: operands overlap in an unsupported way");
}

Result<Region2D> FakeRegion2DOps::intersect(const Region2D& a, const Region2D& b) const {
  auto ca = decompose(a), cb = decompose(b);
  if (!ca.ok()) return ca.error();
  if (!cb.ok()) return cb.error();
  if (ca.value().empty() || cb.value().empty()) return Region2D{};
  if (disjoint(regionBounds(ca.value()), regionBounds(cb.value()))) return Region2D{};
  if (cb.value().size() == 1 && cb.value()[0].holes.empty() &&
      containingComponent(ca.value(), cb.value()[0].outer))
    return compose(cb.value());
  if (ca.value().size() == 1 && ca.value()[0].holes.empty() &&
      containingComponent(cb.value(), ca.value()[0].outer))
    return compose(ca.value());
  return makeError(ErrorCode::kUnsupported, "fake intersect: operands overlap in an unsupported way");
}

}  // namespace cam::fakes
