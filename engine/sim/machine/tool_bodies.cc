// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
#include "engine/sim/machine/tool_bodies.h"

#include <algorithm>
#include <cmath>

#include "engine/types/units.h"

namespace cam::sim::machine {
namespace {

// Polyline circumscribed about the quarter arc of radius r centred at c, from the bottom
// tangent point (c.x, c.y - r) to the side tangent point (c.x + r, c.y); the tangent points
// themselves are not emitted, only the corners between them (each on two tangent lines).
void circumscribedQuarter(Vec2 c, double r, std::vector<Vec2>& out) {
  int n = 1;
  while (r * (1.0 / std::cos(kPi / 4.0 / n) - 1.0) > kCornerPolylineOversize && n < 4096) ++n;
  const double step = (kPi / 2.0) / n, rho = r / std::cos(step / 2.0);
  for (int k = 0; k < n; ++k) {
    const double a = -kPi / 2.0 + (k + 0.5) * step;
    out.push_back({c.x + rho * std::cos(a), c.y + rho * std::sin(a)});
  }
}

void push(std::vector<Vec2>& v, Vec2 p) {
  if (v.empty() || std::fabs(v.back().x - p.x) > 1e-12 || std::fabs(v.back().y - p.y) > 1e-12) v.push_back(p);
}

}  // namespace

Result<ToolProfiles> toolProfiles(const ToolAssembly& tool) {
  const Cutter& c = tool.cutter;
  if (!(c.diameter > 0) || !std::isfinite(c.diameter))
    return makeError(ErrorCode::kInvalidArgument, "tool: cutter diameter must be > 0");
  if (!(c.fluteLength > 0) || !std::isfinite(c.fluteLength))
    return makeError(ErrorCode::kInvalidArgument, "tool: flute length must be > 0 (non-flute contact needs it)");
  if (!(tool.gaugeLength > 0) || !std::isfinite(tool.gaugeLength))
    return makeError(ErrorCode::kInvalidArgument, "tool: gauge length must be > 0");
  if (tool.holder.profile.size() < 2) return makeError(ErrorCode::kInvalidArgument, "tool: holder profile needs at least 2 points");
  ToolProfiles p;
  p.gaugeLength = tool.gaugeLength;
  const double R = 0.5 * c.diameter;
  double top = c.fluteLength;
  std::vector<Vec2>& f = p.flutes;
  switch (c.shape) {
    case CutterShape::kBall:
      push(f, {0.0, 0.0});
      circumscribedQuarter({0.0, R}, R, f);
      top = std::max(top, R);
      break;
    case CutterShape::kBull: {
      const double cr = std::clamp(c.cornerRadius, 0.0, R);
      if (cr > 0) {
        push(f, {R - cr, 0.0});
        circumscribedQuarter({R - cr, cr}, cr, f);
        top = std::max(top, cr);
      } else {
        push(f, {R, 0.0});
      }
      break;
    }
    case CutterShape::kDrill:
    case CutterShape::kSpotDrill:
    case CutterShape::kChamfer: {
      const double tr = std::clamp(0.5 * c.tipDiameter, 0.0, R);
      const double half = 0.5 * c.tipAngle;
      if (half > 0 && half < kPi / 2 && tr < R) {
        const double h = (R - tr) / std::tan(half);
        push(f, {tr, 0.0});
        push(f, {R, h});
        top = std::max(top, h);
      } else {
        push(f, {R, 0.0});
      }
      break;
    }
    default:  // flat, tap, thread mill, face mill: cylinder at the nominal diameter
      push(f, {R, 0.0});
      break;
  }
  push(f, {R, top});

  double lowestHolder = tool.gaugeLength;  // height of the holder's lowest point above the tip
  for (const auto& q : tool.holder.profile) {
    if (!std::isfinite(q.x) || !std::isfinite(q.y) || q.x < 0 || q.y < 0 || q.y > tool.gaugeLength)
      return makeError(ErrorCode::kInvalidArgument,
                       "tool: holder profile point outside radius >= 0, 0 <= distance below gauge line <= gauge length");
    p.holder.push_back({q.x, tool.gaugeLength - q.y});
    lowestHolder = std::min(lowestHolder, tool.gaugeLength - q.y);
  }
  const double rs = c.shankDiameter > 0 ? 0.5 * c.shankDiameter : R;
  const double shankTop = std::max(tool.stickOut, lowestHolder);
  if (shankTop > top + 1e-9) p.shank = std::vector<Vec2>{{rs, top}, {rs, shankTop}};
  return p;
}

Result<std::vector<Vec2>> erodeProfile(const std::vector<Vec2>& profile, double radial, double up) {
  if (profile.size() < 2 || !(radial >= 0) || !(up >= 0))
    return makeError(ErrorCode::kInvalidArgument, "erode: bad profile or amounts");
  std::vector<Vec2> out;
  auto inside = [radial](Vec2 p) { return p.x >= radial; };
  auto emit = [&](Vec2 p) { push(out, {p.x - radial, p.y + up}); };
  if (inside(profile[0])) emit(profile[0]);
  for (std::size_t k = 0; k + 1 < profile.size(); ++k) {
    const Vec2 a = profile[k], b = profile[k + 1];
    if (inside(a) != inside(b)) {
      const double t = (radial - a.x) / (b.x - a.x);
      emit({radial, a.y + (b.y - a.y) * t});
    }
    if (inside(b)) emit(b);
  }
  bool solid = false;
  for (const auto& p : out) solid = solid || p.x > 1e-9;
  if (out.size() < 2 || !solid) return makeError(ErrorCode::kInvalidArgument, "erode: nothing left of the profile");
  return out;
}

}  // namespace cam::sim::machine
