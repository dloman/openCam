// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
// Planar regions bounded by closed loops of lines and arcs.
//
// Conventions (all backends must follow them):
//   * Every loop is closed: end of segment i == start of segment i+1, last end == first start.
//   * Outer boundaries are counter-clockwise (positive signed area), holes clockwise.
//   * A Region2D may hold several disjoint outer loops, each followed by zero or more holes;
//     order of loops is not significant.
//   * An empty Region2D (no loops) is the empty set.
#pragma once

#include <vector>

#include "engine/types/curve2d.h"

namespace cam {

struct Loop2D {
  std::vector<CurveSeg2> segs;
};

struct Region2D {
  std::vector<Loop2D> loops;
  bool empty() const { return loops.empty(); }
};

// Signed area enclosed by a closed loop (positive when counter-clockwise), exact for arcs.
double signedArea(const Loop2D& loop);
// Total area of a region: sum of signed loop areas (holes subtract).
double area(const Region2D& region);

bool isClosed(const Loop2D& loop, double tol = 1e-9);
bool isCounterClockwise(const Loop2D& loop);
Loop2D reversed(const Loop2D& loop);
Box2 bounds(const Loop2D& loop);
Box2 bounds(const Region2D& region);
double perimeter(const Loop2D& loop);

// Constructors for common shapes (outer orientation, i.e. counter-clockwise).
Loop2D makeRectangle(Vec2 min, Vec2 max);
Loop2D makeCircle(Vec2 center, double radius);
// Rectangle [min,max] with corner radius r (0 <= r <= half the shorter side).
Loop2D makeRoundedRectangle(Vec2 min, Vec2 max, double r);

}  // namespace cam
