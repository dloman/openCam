// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
#include "engine/sim/machine/tool_changer.h"

#include <algorithm>
#include <cmath>
#include <numbers>
#include <vector>

namespace cam::sim::machine {
namespace {

double cross2(Vec2 o, Vec2 a, Vec2 b) { return (a.x - o.x) * (b.y - o.y) - (a.y - o.y) * (b.x - o.x); }

// Andrew's monotone chain: counter-clockwise hull, collinear points dropped. Deterministic.
std::vector<Vec2> convexHull(std::vector<Vec2> p) {
  std::sort(p.begin(), p.end(), [](Vec2 u, Vec2 v) { return u.x < v.x || (u.x == v.x && u.y < v.y); });
  std::vector<Vec2> h(2 * p.size());
  std::size_t k = 0;
  for (std::size_t i = 0; i < p.size(); ++i) {
    while (k >= 2 && cross2(h[k - 2], h[k - 1], p[i]) <= 0) --k;
    h[k++] = p[i];
  }
  for (std::size_t i = p.size() - 1, t = k + 1; i > 0; --i) {
    while (k >= t && cross2(h[k - 2], h[k - 1], p[i - 1]) <= 0) --k;
    h[k++] = p[i - 1];
  }
  h.resize(k - 1);
  return h;
}

}  // namespace

Result<Mesh> envelopeMesh(const ChangerEnvelope& e) {
  if (!(e.radius > 0) || !(e.zLow < e.zHigh) || !std::isfinite(e.radius) || !std::isfinite(e.zLow) ||
      !std::isfinite(e.zHigh) || !std::isfinite(e.a.x) || !std::isfinite(e.a.y) || !std::isfinite(e.b.x) ||
      !std::isfinite(e.b.y))
    return makeError(ErrorCode::kInvalidArgument, "tool changer envelope: needs radius > 0 and zLow < zHigh");
  const int n = kChangerPolygonSides;
  // Circumscribed polygon: its edges are tangent to the circle, so it contains the circle.
  const double rc = e.radius / std::cos(std::numbers::pi / n);
  std::vector<Vec2> pts;
  for (Vec2 c : {e.a, e.b})
    for (int i = 0; i < n; ++i) {
      const double t = 2.0 * std::numbers::pi * i / n;
      pts.push_back({c.x + rc * std::cos(t), c.y + rc * std::sin(t)});
    }
  const std::vector<Vec2> hull = convexHull(pts);
  const auto m = static_cast<std::uint32_t>(hull.size());
  Mesh mesh;
  for (Vec2 p : hull) mesh.vertices.push_back({p.x, p.y, e.zLow});
  for (Vec2 p : hull) mesh.vertices.push_back({p.x, p.y, e.zHigh});
  auto tri = [&](std::uint32_t i, std::uint32_t j, std::uint32_t k) {
    mesh.indices.insert(mesh.indices.end(), {i, j, k});
  };
  // Hull is counter-clockwise seen from +z: the top keeps that order, the bottom reverses it.
  for (std::uint32_t i = 1; i + 1 < m; ++i) {
    tri(m, m + i, m + i + 1);
    tri(0, i + 1, i);
  }
  for (std::uint32_t i = 0; i < m; ++i) {
    const std::uint32_t j = (i + 1) % m;
    tri(i, j, m + j);
    tri(i, m + j, m + i);
  }
  return mesh;
}

double boxDistance(const Box3& p, const Box3& q) {
  const double dx = std::max({0.0, p.min.x - q.max.x, q.min.x - p.max.x});
  const double dy = std::max({0.0, p.min.y - q.max.y, q.min.y - p.max.y});
  const double dz = std::max({0.0, p.min.z - q.max.z, q.min.z - p.max.z});
  return std::sqrt(dx * dx + dy * dy + dz * dz);
}

}  // namespace cam::sim::machine
