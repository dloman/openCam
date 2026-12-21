// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
// Conformance suite for the CollisionWorld port (RFC 0008). Every backend (fake, FCL adapter,
// native) registers it from its test main:
//
//   cam::conformance::registerCollisionWorldSuite("fcl", [] { return makeFclCollisionWorld(); });
//
// Cases use only shapes the fake supports exactly (axis-aligned boxes, z-axis cylinders built by
// cylinderMesh, stepped revolved profiles), with translation-only poses, so every expected value
// is analytic. Cylinder cases put the closest points on polygon vertices (angle 0 and pi), where
// the regular-polygon mesh and its circumscribed cylinder agree exactly.
//
// Tolerances
//   Distances on meshes: 1e-6 mm (the port contract).
//   Revolved solids: a backend may tessellate them conservatively (the tessellated solid
//   contains the true one). The reported distance must lie in [true - kRevolvedTolerance,
//   true + 1e-6]: never larger than the true distance, and at most kRevolvedTolerance smaller.
//   Sweeps: reported t <= true t (+1e-12 for rounding of the analytic value), and t >= true
//   t - 1e-6.
#pragma once

#include <functional>
#include <memory>
#include <string>

#include "engine/ports/collision_world.h"
#include "engine/types/mesh.h"
#include "engine/types/vec.h"

namespace cam::conformance {

// Largest amount (mm) a backend may over-size a revolved solid by when it tessellates it.
inline constexpr double kRevolvedTolerance = 0.01;

using CollisionWorldFactory = std::function<std::unique_ptr<CollisionWorld>()>;
void registerCollisionWorldSuite(const std::string& backendName, CollisionWorldFactory factory);

// Analytic fixture meshes: closed, outward-oriented (counter-clockwise seen from outside),
// vertices shared between triangles.
// Axis-aligned box [lo, hi]; 8 vertices, 12 triangles.
Mesh boxMesh(Vec3 lo, Vec3 hi);
// Cylinder along +z: base circle centred at `base`, radius, height. Regular `segments`-gon
// inscribed in the circle with a vertex at angle 0 (and at pi when segments is even), plus one
// centre vertex per cap. segments >= 3.
Mesh cylinderMesh(Vec3 base, double radius, double height, int segments = 64);
// UV sphere: every vertex on the sphere; poles on the z axis; rings >= 2, segments >= 3.
Mesh sphereMesh(Vec3 centre, double radius, int rings = 16, int segments = 32);

}  // namespace cam::conformance
