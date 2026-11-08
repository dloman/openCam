// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
// FakeRegion2DOps: exact results for a documented subset of shapes, so operations can be
// developed before the Clipper2 adapter exists and so the conformance suite has an exact
// reference.
//
// Supported loops: axis-aligned rectangles, full circles, and axis-aligned rounded rectangles
// (as produced by makeRectangle / makeCircle / makeRoundedRectangle, in either orientation).
// Supported operations:
//   offset     any delta, JoinType::kRound (and kMiter for rectangles grown outward).
//              Returns kUnsupported if offset loops would interact (outer reaching a hole,
//              holes reaching each other).
//   unite / subtract / intersect
//              only disjoint operands, or a single-loop operand inside a component whose
//              outer boundary is an axis-aligned rectangle. Anything else -> kUnsupported.
#pragma once

#include "engine/ports/region2d_ops.h"

namespace cam::fakes {

class FakeRegion2DOps final : public Region2DOps {
 public:
  Region2DCapabilities capabilities() const override { return {true, false}; }
  double tolerance() const override { return 1e-9; }
  Result<Region2D> offset(const Region2D& region, double delta, JoinType join) const override;
  Result<Region2D> unite(const Region2D& a, const Region2D& b) const override;
  Result<Region2D> subtract(const Region2D& a, const Region2D& b) const override;
  Result<Region2D> intersect(const Region2D& a, const Region2D& b) const override;
};

}  // namespace cam::fakes
