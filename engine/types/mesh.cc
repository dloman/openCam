// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
#include "engine/types/mesh.h"

namespace cam {

bool isStructurallyValid(const Mesh& m) {
  if (m.indices.size() % 3 != 0) return false;
  for (auto i : m.indices)
    if (i >= m.vertices.size()) return false;
  return m.faceIds.empty() || m.faceIds.size() == m.triangleCount();
}

Box3 bounds(const Mesh& m) {
  Box3 b;
  for (const auto& v : m.vertices) b.expand(v);
  return b;
}

double surfaceArea(const Mesh& m) {
  double a = 0.0;
  for (std::size_t t = 0; t < m.triangleCount(); ++t) {
    const Vec3& p = m.vertices[m.indices[3 * t]];
    const Vec3& q = m.vertices[m.indices[3 * t + 1]];
    const Vec3& r = m.vertices[m.indices[3 * t + 2]];
    a += 0.5 * norm(cross(q - p, r - p));
  }
  return a;
}

double signedVolume(const Mesh& m) {
  double v = 0.0;
  for (std::size_t t = 0; t < m.triangleCount(); ++t) {
    const Vec3& p = m.vertices[m.indices[3 * t]];
    const Vec3& q = m.vertices[m.indices[3 * t + 1]];
    const Vec3& r = m.vertices[m.indices[3 * t + 2]];
    v += dot(p, cross(q, r)) / 6.0;
  }
  return v;
}

}  // namespace cam
