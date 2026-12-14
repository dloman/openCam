// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
// Arc and helix fitting (reference/03 section 3): replace dense polylines with lines and true
// circular arcs, or with linear and helical XY moves for 3D polylines.
//
// Contract:
//   - Every input point lies within `tolerance` of the output, and every output arc lies
//     within `tolerance` of the input chords it replaces.
//   - Output segments are contiguous: the first starts at the first input point, each starts
//     where the previous one ends, and every segment endpoint is an input point (bit-exact).
//   - Arcs never sweep more than `maxSweep` and have a radius in [minRadius, maxRadius].
//     Anything flatter than maxRadius becomes lines.
//   - Helical moves keep Z linear in the swept angle (constant pitch), as G2/G3 with Z do.
//   - Deterministic: the same input and build give bit-identical output. Endpoints are
//     copied from the input; centers can differ in the last bits between compilers (FMA
//     contraction), and a run that fits right at the tolerance can split differently.
// Consecutive duplicate points (closer than kLengthEps) are dropped first. Fewer than two
// distinct points give an empty result.
#pragma once

#include <span>
#include <vector>

#include "engine/types/curve2d.h"
#include "engine/types/result.h"
#include "engine/types/toolpath.h"
#include "engine/types/units.h"
#include "engine/types/vec.h"

namespace cam::geometry {

struct ArcFitOptions {
  double tolerance = 0.01;    // mm, > 0
  double maxSweep = kPi;      // rad per arc, in (0, 2π)
  double minRadius = 0.0;     // mm; smaller arcs are not emitted
  double maxRadius = 1.0e4;   // mm; flatter arcs become lines (> minRadius)
};

// Lines and arcs for a 2D polyline.
Result<std::vector<CurveSeg2>> fitArcs(std::span<const Vec2> points, const ArcFitOptions& options);

// Linear and XY helical moves for a 3D polyline that starts at points[0]. Every move gets
// `feed` and `type`. ArcMove::center.z is the arc's start Z; turns is always 0.
Result<std::vector<Move>> fitMoves(std::span<const Vec3> points, const ArcFitOptions& options,
                                   double feed = 0.0, MoveType type = MoveType::kCutting);

// Douglas-Peucker: the subset of points (first and last always kept) such that every dropped
// point is within tolerance of the kept polyline. Use it for lines only; fitArcs wants the
// dense points.
std::vector<Vec2> simplifyPolyline(std::span<const Vec2> points, double tolerance);
std::vector<Vec3> simplifyPolyline(std::span<const Vec3> points, double tolerance);

}  // namespace cam::geometry
