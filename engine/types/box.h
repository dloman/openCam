// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
// Axis-aligned bounding boxes.
#pragma once

#include <algorithm>
#include <limits>

#include "engine/types/vec.h"

namespace cam {

struct Box2 {
  Vec2 min{std::numeric_limits<double>::infinity(), std::numeric_limits<double>::infinity()};
  Vec2 max{-std::numeric_limits<double>::infinity(), -std::numeric_limits<double>::infinity()};

  bool empty() const { return min.x > max.x || min.y > max.y; }
  void expand(Vec2 p) {
    min = {std::min(min.x, p.x), std::min(min.y, p.y)};
    max = {std::max(max.x, p.x), std::max(max.y, p.y)};
  }
  void expand(const Box2& b) {
    if (!b.empty()) { expand(b.min); expand(b.max); }
  }
  bool contains(const Box2& b, double tol = 0.0) const {
    return !empty() && !b.empty() && b.min.x >= min.x - tol && b.min.y >= min.y - tol &&
           b.max.x <= max.x + tol && b.max.y <= max.y + tol;
  }
  bool overlaps(const Box2& b, double tol = 0.0) const {
    return !empty() && !b.empty() && b.min.x <= max.x + tol && b.max.x >= min.x - tol &&
           b.min.y <= max.y + tol && b.max.y >= min.y - tol;
  }
  Vec2 size() const { return empty() ? Vec2{} : max - min; }
};

struct Box3 {
  Vec3 min{std::numeric_limits<double>::infinity(), std::numeric_limits<double>::infinity(),
           std::numeric_limits<double>::infinity()};
  Vec3 max{-std::numeric_limits<double>::infinity(), -std::numeric_limits<double>::infinity(),
           -std::numeric_limits<double>::infinity()};

  static Box3 fromMinMax(Vec3 lo, Vec3 hi) { return Box3{lo, hi}; }
  bool empty() const { return min.x > max.x || min.y > max.y || min.z > max.z; }
  void expand(Vec3 p) {
    min = {std::min(min.x, p.x), std::min(min.y, p.y), std::min(min.z, p.z)};
    max = {std::max(max.x, p.x), std::max(max.y, p.y), std::max(max.z, p.z)};
  }
  Vec3 size() const { return empty() ? Vec3{} : max - min; }
};

}  // namespace cam
