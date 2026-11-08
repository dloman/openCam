// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
// 2D curve segments: lines and circular arcs. Toolpaths and regions carry true
// arcs internally; polyline discretization happens only inside adapters/backends.
#pragma once

#include <variant>
#include <vector>

#include "engine/types/box.h"
#include "engine/types/vec.h"

namespace cam {

struct LineSeg2 {
  Vec2 start;
  Vec2 end;
};

// Circular arc from start to end around center. ccw selects direction.
// start == end denotes a full circle (sweep = ±2π).
// Invariant: |start - center| == |end - center| (within tolerance).
struct ArcSeg2 {
  Vec2 start;
  Vec2 end;
  Vec2 center;
  bool ccw = true;
};

using CurveSeg2 = std::variant<LineSeg2, ArcSeg2>;

Vec2 startPoint(const CurveSeg2& s);
Vec2 endPoint(const CurveSeg2& s);

double radius(const ArcSeg2& a);
// Signed sweep angle: (0, 2π] for ccw, [-2π, 0) for cw.
double sweep(const ArcSeg2& a, double tol = 1e-9);
double length(const CurveSeg2& s);

// Point at parameter t in [0, 1] along the segment.
Vec2 pointAt(const CurveSeg2& s, double t);

// Same geometry traversed in the opposite direction.
CurveSeg2 reversed(const CurveSeg2& s);

// Exact bounding box (arcs include their axis-extreme points).
Box2 bounds(const CurveSeg2& s);

}  // namespace cam
