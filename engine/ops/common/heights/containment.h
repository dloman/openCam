// Offset sign rule ported from FreeCAD CAM, https://github.com/FreeCAD/FreeCAD, at commit
// 9c2b215db1fd53729ce759051586c13718c8c50d: src/Mod/CAM/Path/Op/Profile.py (Side
// Inside/Outside, OffsetExtra added to the tool radius). Copyright 2017 sliptonic (FreeCAD
// project). LGPL-2.1-or-later.
//
// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
//
// Containment: where the tool centre may go relative to a machining boundary (reference/04,
// "Containment and heights": tool centre on the boundary, tool inside = boundary minus R,
// tool outside = boundary plus R).
//
// Contract
//   * Pure: the only dependency is the Region2DOps port passed in; deterministic whenever the
//     port is (its contract requires it).
//   * Never throws. Bad arguments return kInvalidArgument; errors from the port (kUnsupported
//     from fakes, kGeometry) are passed through with the containment context prepended.
//   * The boundary is a Region2D (outer loops counter-clockwise, holes clockwise). Holes
//     are islands for kInside and pockets the tool may enter for kOutside; the Minkowski
//     offset handles both: material that shrinks makes holes grow, and vice versa.
#pragma once

#include <optional>
#include <string>

#include "engine/ports/region2d_ops.h"
#include "engine/types/params.h"
#include "engine/types/region2d.h"
#include "engine/types/result.h"

namespace cam::ops {

enum class Containment {
  kOn,       // tool centre on the boundary
  kInside,   // tool stays inside the boundary: centre region = boundary shrunk by R
  kOutside,  // tool stays outside the boundary: centre region = boundary grown by R
};

// Parameter spelling: "on", "inside", "outside".
const char* toString(Containment mode);
std::optional<Containment> containmentFromString(const std::string& s);

struct ContainmentSpec {
  Containment mode = Containment::kInside;
  double toolRadius = 0.0;          // mm; > 0 for kInside / kOutside, >= 0 for kOn
  // Radial stock to leave, mm, added to the tool radius away from the boundary (FreeCAD
  // OffsetExtra). Negative values cut past the boundary, at most by the tool radius. Must be
  // 0 for kOn: a centre-on path has no side to leave stock on.
  double radialStockToLeave = 0.0;
};

// Signed Minkowski delta for Region2DOps::offset (positive grows the region):
//   kOn 0, kInside -(R + leave), kOutside +(R + leave). Validates like toolCentreRegion().
Result<double> containmentOffset(const ContainmentSpec& spec);

// The region whose boundary loops are the tool-centre paths for the boundary:
//   kOn       the boundary itself (copied, no port call),
//   kInside   offset(boundary, -(R + leave)): the centre must stay inside it,
//   kOutside  offset(boundary, +(R + leave)): the centre must stay outside it.
// Offsets use round joins: the exact locus of a round tool's centre.
// An empty result for kInside means the tool does not fit anywhere in the boundary; the
// caller reports it (it is not an error here).
// Errors: empty boundary, open loop, invalid spec (see ContainmentSpec), port errors.
Result<Region2D> toolCentreRegion(const Region2DOps& ops, const Region2D& boundary,
                                  const ContainmentSpec& spec);

// Reads "containment" (string, default `defaultMode`) and "stock_to_leave_radial" (number,
// mm, default 0) from operation parameters; `toolRadius` comes from the operation's tool.
// Errors: unknown containment string, wrong value types, non-finite numbers.
Result<ContainmentSpec> containmentSpecFromParams(const ParamSet& params, Containment defaultMode,
                                                  double toolRadius);

}  // namespace cam::ops
