// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
// Port: 2D region operations (offsets, booleans).
//
// Bootstrap backend: Clipper2 adapter (package G1). Fake: FakeRegion2DOps (exact, but only
// rectangles, circles, rounded rectangles, and simple containment cases).
//
// Contract
//   Inputs and outputs follow the Region2D conventions in engine/types/region2d.h.
//   Accuracy:    backends that discretize arcs must keep every output boundary within
//                `tolerance()` of the exact result (Hausdorff distance), and must refit arcs
//                where the exact result has them, if capabilities().preservesArcs.
//   Threading:   all methods are const and safe to call concurrently.
//   Determinism: identical inputs give identical outputs (loop order and start points too).
//   Errors:      kUnsupported for inputs outside the backend's supported set (fakes);
//                kGeometry for numerically degenerate input; never throws.
#pragma once

#include "engine/types/region2d.h"
#include "engine/types/result.h"

namespace cam {

enum class JoinType { kRound, kMiter, kSquare };

struct Region2DCapabilities {
  bool preservesArcs = false;     // output arcs are true arcs, not polylines
  bool generalInputs = false;     // false for fakes: only documented simple shapes
};

class Region2DOps {
 public:
  virtual ~Region2DOps() = default;

  virtual Region2DCapabilities capabilities() const = 0;
  // Maximum deviation from the exact result this backend guarantees, mm.
  virtual double tolerance() const = 0;

  // Minkowski offset: delta > 0 grows the material, delta < 0 shrinks it.
  // Regions that vanish are removed; loops may split or merge.
  virtual Result<Region2D> offset(const Region2D& region, double delta, JoinType join) const = 0;

  virtual Result<Region2D> unite(const Region2D& a, const Region2D& b) const = 0;
  virtual Result<Region2D> subtract(const Region2D& a, const Region2D& b) const = 0;
  virtual Result<Region2D> intersect(const Region2D& a, const Region2D& b) const = 0;
};

// Morphological opening: removes features narrower than 2r (used for rest machining).
// Defined in terms of the port, so every backend gets it.
inline Result<Region2D> opening(const Region2DOps& ops, const Region2D& region, double r) {
  auto shrunk = ops.offset(region, -r, JoinType::kRound);
  if (!shrunk.ok()) return shrunk.error();
  return ops.offset(shrunk.value(), r, JoinType::kRound);
}

}  // namespace cam
