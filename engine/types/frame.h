// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
// Right-handed orthonormal coordinate frames (setup / WCS / tilted planes).
#pragma once

#include "engine/types/vec.h"

namespace cam {

// A frame maps local coordinates to its parent: p_parent = origin + x*l.x + y*l.y + z*l.z.
// Axes must be orthonormal and right-handed (z == cross(x, y)); see isValid().
struct Frame {
  Vec3 origin{0, 0, 0};
  Vec3 x{1, 0, 0};
  Vec3 y{0, 1, 0};
  Vec3 z{0, 0, 1};

  static Frame identity() { return Frame{}; }
  static Frame translation(Vec3 o) { Frame f; f.origin = o; return f; }

  Vec3 toParent(Vec3 local) const { return origin + x * local.x + y * local.y + z * local.z; }
  Vec3 toLocal(Vec3 parent) const {
    const Vec3 d = parent - origin;
    return {dot(d, x), dot(d, y), dot(d, z)};
  }
  Vec3 directionToParent(Vec3 v) const { return x * v.x + y * v.y + z * v.z; }
  Vec3 directionToLocal(Vec3 v) const { return {dot(v, x), dot(v, y), dot(v, z)}; }

  bool isValid(double tol = 1e-9) const {
    return nearlyEqual(norm(x), 1.0, tol) && nearlyEqual(norm(y), 1.0, tol) &&
           nearlyEqual(dot(x, y), 0.0, tol) && nearlyEqual(cross(x, y), z, tol);
  }
};

}  // namespace cam
