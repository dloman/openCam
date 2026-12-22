// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
// CollisionWorld (RFC 0008) backed by FCL 0.7.0 (BSD-3-Clause), task V4. The only package that
// sees FCL or Eigen. Safety-critical: decides whether the simulator reports a contact.
//
// What FCL does here: bounding-volume hierarchies (OBBRSS) over triangle meshes and exact
// triangle-triangle distance (fcl::distance with rel_err = abs_err = 0), plus the list of
// intersecting triangle pairs (fcl::collide) for the touching/penetrating distinction. FCL's
// primitive shapes, GJK/EPA, signed distance and continuous collision are not used.
//
// Geometry
//   kMesh:     vertices are welded (exact duplicates merged); the mesh must then be closed
//              (every edge used once in each direction) with positive signed volume, otherwise
//              kInvalidArgument. Distances are exact on the given triangles (floating point).
//   kRevolved: tessellated CONSERVATIVELY by tessellateRevolved(): each ring is a regular
//              N-gon CIRCUMSCRIBED about the profile circle, so at every height the polygon
//              contains the true circle and the tessellated solid contains the true solid of
//              revolution (also between rings: each side face is tangent to the true cone or
//              cylinder along its mid-angle line). N is chosen so the polygon corners stand at
//              most kFclRevolvedMaxOversize outside the true surface. Reported distances to a
//              revolved body are therefore never larger than the true distance, and at most
//              kFclRevolvedMaxOversize smaller.
//
// Distance and contact
//   - FCL measures surface-to-surface distance. If it is > 0, one vertex of each body is
//     tested against the other with a generalised winding number; a body entirely inside the
//     other is reported at distance 0, penetrating (FCL alone would report a positive gap).
//   - Distances <= 1e-9 mm are reported as 0 (touching or penetrating). Penetrating is true
//     when two triangles cross transversally along a segment longer than 1e-9 mm, when two
//     coplanar triangles with the same outward normal overlap with positive area, or when a
//     vertex of a touching triangle lies strictly inside the other solid. Exotic coincident
//     configurations outside these tests may report penetrating = false; the distance is 0
//     either way, so no contact is lost.
//
// Sweep (pure translation by v from `from` to `to`): exact swept-volume bisection, not FCL's
// continuous collision. For an interval [ta, tb] the moving body's swept boundary is covered by
// the triangle soup {body at ta, body at tb, every mesh edge swept from ta to tb}
// (parallelograms). For each other body B the interval is "clean" when the soup is farther than
// the clearance from B and no connected component of B has a vertex inside the swept solid
// (segment-vs-solid test). Starting from a clean static check at t = 0, the first unclean
// interval is found by bisection down to a width of kFclSweepTolerance in t, and its left end is
// reported. Hence the reported t never exceeds the true first-contact fraction, is within
// kFclSweepTolerance of it, and no contact is missed (proof in fcl_collision_world.cc). The
// Proximity reported at t may be up to |v| * kFclSweepTolerance farther than the clearance.
//
// Fast paths (see clean(), soupWithin() and pairWithin() in the .cc): soup triangles provably
// farther than the clearance from the other body (by bounding boxes) are dropped, and "is
// anything within the clearance?" is answered by walking the other body's BVH with our own
// node boxes, stopping at the first triangle pair within the clearance, instead of building
// a BVH for the soup and computing the exact least distance. Same triangles, same
// triangle-distance calls: neither can hide a contact, and results equal the reference
// path's except possibly for a distance within FCL's rounding (~1e-12 mm) of the clearance.
//
// Rotation in poses is supported for query(); sweep() rejects rotation (kInvalidArgument).
// Determinism: queries are single-threaded, pairs visited in id order, results sorted.
// Errors: FCL exceptions are caught and returned as kInternal; BVH build failures as kGeometry.
#pragma once

#include <memory>
#include <vector>

#include "engine/ports/collision_world.h"
#include "engine/types/mesh.h"
#include "engine/types/result.h"
#include "engine/types/vec.h"

namespace cam::adapters {

// Largest distance (mm) a tessellated revolved surface stands outside the true one.
inline constexpr double kFclRevolvedMaxOversize = 0.01;
// Width in t of the final bisection interval of a sweep.
inline constexpr double kFclSweepTolerance = 1e-9;

std::unique_ptr<CollisionWorld> makeFclCollisionWorld();

// Debug switch for tests: fastPaths = false runs every sweep the reference way (full soups,
// FCL's own distance). Tests compare the two.
struct FclOptions {
  bool fastPaths = true;
};
std::unique_ptr<CollisionWorld> makeFclCollisionWorld(const FclOptions& options);

// Closed, outward-oriented mesh containing the solid of revolution of `profile` (x = radius,
// y = z, closed by the axis) about local +z, with every surface point at most `maxOversize`
// outside the true surface. kInvalidArgument for fewer than 2 points, negative or non-finite
// values, or a profile that encloses no volume.
Result<Mesh> tessellateRevolved(const std::vector<Vec2>& profile, double maxOversize = kFclRevolvedMaxOversize);

// Number of sides of a circumscribed regular polygon whose corners stand at most `maxOversize`
// outside a circle of radius r: r * (1 / cos(pi / n) - 1) <= maxOversize. At least 16.
int circumscribedSides(double r, double maxOversize);

}  // namespace cam::adapters
