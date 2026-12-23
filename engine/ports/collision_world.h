// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
// Port: rigid-body proximity and contact queries between posed solids.
//
// Backend: FCL or Coal (chosen in task V4, recorded in the registry). Fake: FakeCollisionWorld
// (spheres-and-boxes bounding volumes, exact for the analytic conformance cases).
//
// Contract
//   Geometry: closed, outward-oriented triangle meshes, or solids of revolution about local +z
//             given as a profile (x = radius >= 0, y = local z), closed by the axis.
//   Poses:    Frame from body-local to world coordinates, mm. Bodies start at identity.
//   Distance: Euclidean distance between the solids, exact on the given geometry to 1e-6 mm.
//             0 when touching or penetrating; `penetrating` tells them apart.
//   Sweep:    pure translation only (from and to have the same axes within 1e-12); otherwise
//             kInvalidArgument. Callers sample rotations themselves. The reported fraction t
//             never exceeds the true first-contact fraction, and a contact is never missed.
//   Filters:  pairs on the ignore list, and pairs of bodies in the same nonzero group, are
//             never reported.
//   Order:    results sorted by (first id, second id) with first < second.
//   Threading: const methods may run concurrently with each other, never with a mutating call.
//   Determinism: same calls in the same order -> same results, any thread count.
//   Errors:   no exceptions; adapters catch library errors and return kGeometry or kInternal.
#pragma once

#include <optional>
#include <string>
#include <vector>

#include "engine/types/frame.h"
#include "engine/types/ids.h"
#include "engine/types/mesh.h"
#include "engine/types/result.h"
#include "engine/types/vec.h"

namespace cam {

struct CollisionGeometry {
  enum class Kind { kMesh, kRevolved } kind = Kind::kMesh;
  Mesh mesh;                       // kMesh
  std::vector<Vec2> profile;       // kRevolved: ordered along the solid, from one end to the other
};

struct Proximity {
  CollisionBodyId first;
  CollisionBodyId second;
  double distance = 0.0;           // mm, >= 0
  bool penetrating = false;
  Vec3 pointOnFirst;               // closest points, world frame (any contact point if touching)
  Vec3 pointOnSecond;
};

struct SweepContact {
  double t = 0.0;                  // fraction of the move in [0, 1] at first contact
  Proximity at;                    // configuration at t
};

class CollisionWorld {
 public:
  virtual ~CollisionWorld() = default;

  // group 0 = no group. Name is for reports; must be unique.
  virtual Result<CollisionBodyId> addBody(const std::string& name, const CollisionGeometry& geometry,
                                          int group) = 0;
  // Replaces a body's geometry, keeping id, pose, group, and ignore entries (stock updates).
  virtual Status setGeometry(CollisionBodyId body, const CollisionGeometry& geometry) = 0;
  virtual Status setPose(CollisionBodyId body, const Frame& pose) = 0;
  virtual Status ignorePair(CollisionBodyId a, CollisionBodyId b) = 0;

  virtual Result<std::string> name(CollisionBodyId body) const = 0;
  // Every non-filtered pair whose distance is <= clearance.
  virtual Result<std::vector<Proximity>> query(double clearance) const = 0;
  // First pose along a straight translation of `moving` from `from` to `to` where any
  // non-filtered pair involving `moving` comes within clearance; nullopt if none. Does not
  // change the stored pose.
  virtual Result<std::optional<SweepContact>> sweep(CollisionBodyId moving, const Frame& from,
                                                    const Frame& to, double clearance) const = 0;
};

}  // namespace cam
