# 0008 CollisionWorld port

Status: accepted. Date: 2026-12-18. Author: Claude Code session, for the founder. Accepted by the
founder 2026-12-21.

## Problem

Machine simulation (task V4) checks every posed body against every other: machine parts, the
tool assembly, fixtures, and stock. That needs distance and contact queries between triangle
meshes with bounding-volume hierarchies: proven code exists (FCL, BSD-3-Clause; Coal, formerly
hpp-fcl, BSD-2-Clause), and writing our own is not justified. Rule 2 puts any such library
behind a port; no port covers it today. `StockModel::isClear` answers only "does the tool touch
material", not "does the trunnion hit the head".

## Proposal

A new port `engine/ports/collision_world.h`, and one new id in `engine/types/ids.h`.

```diff
 // engine/types/ids.h
+// Body in a CollisionWorld. Assigned 1, 2, 3, ... in the order bodies are added. 0 is invalid.
+struct CollisionBodyId {
+  std::uint64_t value = 0;
+  bool valid() const { return value != 0; }
+  auto operator<=>(const CollisionBodyId&) const = default;
+};
```

```cpp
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
```

Rules:
- **Translation-only sweeps.** Continuous collision for rotations differs between libraries
  and is hard to make deterministic. The simulator samples rotary moves with a stated chord
  bound (V4), and uses `sweep` for linear segments, which are the common case on 3-axis and 3+2
  work.
- **Revolved solids** describe tools and holders exactly from `ToolAssembly` without
  tessellation error. Backends that cannot use them directly tessellate them so the tessellated
  solid **contains** the true one (conservative), and say so in their header.
- **Stock** reaches the world as a mesh exported from a StockModel snapshot; this port knows
  nothing about stock.
- **Groups** keep bodies of one rigid assembly (cutter, shank, holder) from reporting each
  other; ignore entries cover touching neighbours (spindle nose and holder).

## Affected fakes and conformance suites

- New `engine/fakes/fake_collision_world.{h,cc}`: exact for spheres, axis-aligned boxes, and
  z-axis cylinders (recognised from the analytic fixture meshes), kUnsupported otherwise.
- New `engine/conformance/collision_world_conformance.{h,cc}` with
  `registerCollisionWorldSuite(name, factory)`. Cases: separated, touching, and penetrating
  box/box, box/cylinder, cylinder/cylinder with known distances; revolved holder profile vs box;
  groups and ignore list; result order; sweep first-contact fraction against the analytic
  value (reported t <= true t, and within 1e-6 of it); rotation in a sweep rejected; same results
  on repeated runs.
- New adapter `engine/adapters/<fcl|coal>/`, registered in `tools/deps_registry/registry.yaml`
  as `library`, passing the suite.
- No existing port, fake, or suite changes.

## Alternatives considered

- **Extend StockModel with machine-body checks.** Mixes material removal with rigid-body
  queries; a height map cannot represent a trunnion.
- **Write our own BVH and triangle tests.** Distance queries with robust closest points are
  exactly what FCL and Coal have hardened for years; rule "reuse first" applies.
- **Manifold mesh booleans for contact (non-empty intersection).** Answers touch / no-touch
  only, no distance for near misses, and is much slower per query.
- **Full continuous collision with rotation.** Possible in FCL, but its determinism and
  conservativeness are hard to guarantee across versions; sampling with a stated bound is
  easier to review for a safety-critical check.

## Decision

Accepted by the founder on 2026-12-21, as proposed.
