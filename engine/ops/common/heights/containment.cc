// Offset sign rule ported from FreeCAD CAM, https://github.com/FreeCAD/FreeCAD, at commit
// 9c2b215db1fd53729ce759051586c13718c8c50d: src/Mod/CAM/Path/Op/Profile.py (Side
// Inside/Outside, OffsetExtra added to the tool radius). Copyright 2017 sliptonic (FreeCAD
// project). LGPL-2.1-or-later.
//
// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
//
// What is kept from FreeCAD Profile.py: offset = tool radius + extra offset, negated for the
// inside. What is new: the centre-on mode as its own case, the limits on the extra offset,
// and doing the offset on whole regions (with holes) through the Region2DOps port.
#include "engine/ops/common/heights/containment.h"

#include <cmath>
#include <sstream>
#include <string>

namespace cam::ops {
namespace {

Error invalid(const std::string& message) { return makeError(ErrorCode::kInvalidArgument, message); }

std::string fmt(double v) {
  std::ostringstream os;
  os << v;
  return os.str();
}

}  // namespace

const char* toString(Containment mode) {
  switch (mode) {
    case Containment::kOn: return "on";
    case Containment::kInside: return "inside";
    case Containment::kOutside: return "outside";
  }
  return "unknown";
}

std::optional<Containment> containmentFromString(const std::string& s) {
  if (s == "on") return Containment::kOn;
  if (s == "inside") return Containment::kInside;
  if (s == "outside") return Containment::kOutside;
  return std::nullopt;
}

Result<double> containmentOffset(const ContainmentSpec& spec) {
  if (!std::isfinite(spec.toolRadius) || spec.toolRadius < 0.0)
    return invalid("containment: tool radius (" + fmt(spec.toolRadius) + ") must be finite and not negative");
  if (!std::isfinite(spec.radialStockToLeave))
    return invalid("containment: radial stock to leave must be finite");

  if (spec.mode == Containment::kOn) {
    // The centre follows the boundary; stock to leave would need a side, which "on" lacks.
    if (spec.radialStockToLeave != 0.0)
      return invalid("containment on: radial stock to leave (" + fmt(spec.radialStockToLeave) +
                     ") must be 0 because a centre-on path has no side");
    return 0.0;
  }

  // Inside / outside need a real tool: with R = 0 they silently become "on".
  if (!(spec.toolRadius > 0.0))
    return invalid(std::string("containment ") + toString(spec.mode) + ": tool radius must be positive");
  // A negative stock to leave larger than R would flip the offset direction and put the
  // tool centre on the wrong side of the boundary.
  if (spec.radialStockToLeave < -spec.toolRadius)
    return invalid("containment: negative radial stock to leave (" + fmt(spec.radialStockToLeave) +
                   ") exceeds the tool radius (" + fmt(spec.toolRadius) + ")");

  // FreeCAD Profile.py: offset = radius + OffsetExtra; negated when Side == "Inside".
  const double magnitude = spec.toolRadius + spec.radialStockToLeave;
  return spec.mode == Containment::kInside ? -magnitude : magnitude;
}

Result<Region2D> toolCentreRegion(const Region2DOps& ops, const Region2D& boundary,
                                  const ContainmentSpec& spec) {
  if (boundary.empty()) return invalid("containment: machining boundary is empty");
  for (std::size_t i = 0; i < boundary.loops.size(); ++i) {
    if (boundary.loops[i].segs.empty() || !isClosed(boundary.loops[i]))
      return invalid("containment: boundary loop " + std::to_string(i) + " is not closed");
  }
  auto delta = containmentOffset(spec);
  if (!delta.ok()) return delta.error();
  // Zero offset (centre on, or R + leave == 0): the boundary is already the centre path.
  if (delta.value() == 0.0) return boundary;

  auto out = ops.offset(boundary, delta.value(), JoinType::kRound);
  if (!out.ok()) {
    return makeError(out.error().code, std::string("containment ") + toString(spec.mode) +
                                           ": offset by " + fmt(delta.value()) + " failed: " +
                                           out.error().message);
  }
  return out;
}

Result<ContainmentSpec> containmentSpecFromParams(const ParamSet& params, Containment defaultMode,
                                                  double toolRadius) {
  ContainmentSpec spec;
  spec.mode = defaultMode;
  spec.toolRadius = toolRadius;
  if (params.has("containment")) {
    const auto s = params.getString("containment");
    if (!s) return invalid("parameter containment must be a string");
    const auto mode = containmentFromString(*s);
    if (!mode) return invalid("parameter containment: unknown mode '" + *s + "' (expected on, inside or outside)");
    spec.mode = *mode;
  }
  if (params.has("stock_to_leave_radial")) {
    const auto v = params.getDouble("stock_to_leave_radial");
    if (!v) return invalid("parameter stock_to_leave_radial must be a number");
    if (!std::isfinite(*v)) return invalid("parameter stock_to_leave_radial must be finite");
    spec.radialStockToLeave = *v;
  }
  return spec;
}

}  // namespace cam::ops
