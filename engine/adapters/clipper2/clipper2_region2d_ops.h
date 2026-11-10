// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
// Clipper2Region2DOps: Region2DOps backed by Clipper2 (package G1). Clipper2 headers stay in
// the .cc file; callers see only the port.
//
// Contract (in addition to engine/ports/region2d_ops.h)
//   Scaling:     coordinates are rounded to an integer grid of kScale = 1e4 per mm (0.1 um).
//                Inputs must be finite with |coordinate| <= kMaxCoordinate, otherwise
//                kInvalidArgument.
//   Arcs:        input arcs are discretized into chords whose sagitta is at most 0.4 *
//                tolerance(); round joins use a Clipper2 arc tolerance of 0.4 * tolerance().
//                With grid rounding (< 0.08 um) every output boundary stays within
//                tolerance() of the exact result. Output is polylines only
//                (capabilities().preservesArcs == false); arc refitting is package G4.
//   Fill rule:   a point is inside a region when its winding number is positive (Clipper2
//                FillRule::Positive). For well-formed regions (outers CCW, holes CW) this is
//                the usual meaning; for self-intersecting loops only the counter-clockwise
//                lobes count, and overlapping outer loops are united.
//   Joins:       kRound = round arcs, kMiter = miter with limit 2 (sharper corners are
//                squared off at 2 * |delta|), kSquare = squared at exactly |delta|.
//   Output:      outers CCW, each followed by its holes (CW); islands inside holes follow as
//                further outers. Loop order and start points come from Clipper2 and are
//                deterministic for identical inputs.
#pragma once

#include <memory>

#include "engine/ports/region2d_ops.h"

namespace cam::adapters {

class Clipper2Region2DOps final : public Region2DOps {
 public:
  static constexpr double kScale = 1e4;            // integer units per mm
  static constexpr double kMinTolerance = 1e-3;    // mm; leaves room for grid rounding
  static constexpr double kMaxCoordinate = 1e9;    // mm; far inside Clipper2's int64 range

  // tolerance is clamped to at least kMinTolerance.
  explicit Clipper2Region2DOps(double tolerance = kMinTolerance);

  Region2DCapabilities capabilities() const override { return {false, true}; }
  double tolerance() const override { return tolerance_; }

  Result<Region2D> offset(const Region2D& region, double delta, JoinType join) const override;
  Result<Region2D> unite(const Region2D& a, const Region2D& b) const override;
  Result<Region2D> subtract(const Region2D& a, const Region2D& b) const override;
  Result<Region2D> intersect(const Region2D& a, const Region2D& b) const override;

 private:
  double tolerance_;
};

std::unique_ptr<Region2DOps> makeClipper2Ops(double tolerance = Clipper2Region2DOps::kMinTolerance);

}  // namespace cam::adapters
