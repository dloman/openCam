// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
// Triangle meshes. Flat arrays so adapters can hand them to libraries without per-element copies.
#pragma once

#include <cstdint>
#include <vector>

#include "engine/types/box.h"
#include "engine/types/ids.h"
#include "engine/types/vec.h"

namespace cam {

struct Mesh {
  std::vector<Vec3> vertices;
  std::vector<std::uint32_t> indices;  // 3 per triangle, counter-clockwise seen from outside
  std::vector<FaceId> faceIds;         // optional: one per triangle, maps back to B-rep faces

  std::size_t triangleCount() const { return indices.size() / 3; }
  bool hasFaceIds() const { return !faceIds.empty(); }
};

// Structural validity: index count multiple of 3, indices in range, faceIds empty or one per triangle.
bool isStructurallyValid(const Mesh& m);
Box3 bounds(const Mesh& m);
// Sum of triangle areas.
double surfaceArea(const Mesh& m);
// Signed volume (positive for closed, outward-oriented meshes).
double signedVolume(const Mesh& m);

}  // namespace cam
