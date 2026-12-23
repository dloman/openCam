// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
// Fake CollisionWorld (RFC 0008): exact analytic distances for a small set of solids, for tests
// and parallel development of the machine simulation (V4). Test-only.
//
// Supported geometry (anything else is kUnsupported):
//   - Meshes recognised structurally as
//       * an axis-aligned box: exactly the 8 corners of [lo, hi];
//       * a z-axis cylinder: vertices on two z levels, each either on a common axis (cap
//         centres) or at one common radius from it, at least 8 per level. A regular-polygon
//         prism (conformance cylinderMesh) is treated as its circumscribed cylinder, which is
//         exact wherever the closest points are polygon vertices and conservative elsewhere;
//       * a sphere: every vertex at one common distance from the vertex centroid (at least 12
//         vertices, more than two z levels); treated as the circumscribed sphere.
//   - Revolved profiles made of axial and radial segments only (stepped tools: cutter, shank,
//     holder), monotone in z: a union of z-axis cylinders.
//   - Poses: translations only (axes equal to the world axes within 1e-12); other valid frames
//     are kUnsupported.
//
// Queries follow the port contract: distances are exact (closed form), penetrating means the
// interiors overlap by more than 1e-12 mm, results sorted by (first, second). Sweeps use the
// convexity of each part-pair distance along a translation (golden-section minimum, then
// bisection to 1e-13 in t) and report the lower bracket, so t never exceeds the true value.
#pragma once

#include <optional>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include "engine/ports/collision_world.h"

namespace cam::fakes {

class FakeCollisionWorld final : public CollisionWorld {
 public:
  // One convex part in body-local coordinates.
  struct Part {
    enum class Kind { kBox, kCylinder, kSphere } kind = Kind::kBox;
    Vec3 lo;             // box min; cylinder: (axis x, axis y, z min); sphere: centre
    Vec3 hi;             // box max; cylinder: (-, -, z max)
    double radius = 0;   // cylinder and sphere
  };

  Result<CollisionBodyId> addBody(const std::string& name, const CollisionGeometry& geometry,
                                  int group) override;
  Status setGeometry(CollisionBodyId body, const CollisionGeometry& geometry) override;
  Status setPose(CollisionBodyId body, const Frame& pose) override;
  Status ignorePair(CollisionBodyId a, CollisionBodyId b) override;

  Result<std::string> name(CollisionBodyId body) const override;
  Result<std::vector<Proximity>> query(double clearance) const override;
  Result<std::optional<SweepContact>> sweep(CollisionBodyId moving, const Frame& from, const Frame& to,
                                            double clearance) const override;

  // Parts recognised from a geometry (exposed for tests).
  static Result<std::vector<Part>> recognise(const CollisionGeometry& geometry);

 private:
  struct Body {
    std::string name;
    int group = 0;
    Vec3 offset;               // translation-only pose
    std::vector<Part> parts;   // local
  };
  const Body* find(CollisionBodyId id) const;
  bool filtered(CollisionBodyId a, CollisionBodyId b) const;
  Proximity proximity(CollisionBodyId a, Vec3 offsetA, CollisionBodyId b, Vec3 offsetB) const;

  std::vector<Body> bodies_;   // index = id - 1
  std::set<std::pair<std::uint64_t, std::uint64_t>> ignored_;
};

}  // namespace cam::fakes
