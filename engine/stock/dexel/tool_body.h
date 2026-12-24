// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
//
// Package V12: tool bodies as solids of revolution, and the exact interval a straight ray cuts
// from such a body translated along a straight move (any tool orientation).
//
// Body (ProfileBody)
//   A solid of revolution about the tool axis, in the tool frame: h along the axis from the tip
//   (h = 0) toward the holder, rho the radius. The profile is a polyline of rings (rho, h) with h
//   strictly increasing and rho non-decreasing and concave in h, closed by flat caps at the first
//   and last ring, plus an optional sphere on the axis (the ball end). Every such body is convex.
//   Cutter shapes (cutterBodies):
//     flat, face mill        cylinder D/2 from the tip to the cutting length             (exact)
//     ball                   sphere D/2 centred D/2 above the tip, cylinder above it      (exact)
//     bull (corner r)        flat disk D/2 - r, the corner arc as an inscribed polyline    (inner,
//                            sagitta <= cornerTolerance), cylinder above                  bounded)
//     chamfer, spot, drill   tip disk tipDiameter/2, cone of half angle tipAngle/2 up to
//                            D/2, cylinder above                                          (exact)
//     tap, thread mill       cylinder of the ISO minor radius D/2 - 0.541266 * pitch (0.75 * D/2
//                            without a pitch): the core a thread tool surely clears       (inner)
//   Cutting length: Cutter::fluteLength, else ToolAssembly::stickOut, else 4 * D. Above it the
//   shank (radius shankDiameter/2, else D/2) runs to stickOut, and the holder (largest profile
//   radius, profile length) above stickOut. Shank and holder never cut: they are checked only.
//
// Erosion (erode)
//   erode(body, radial, axial) shifts every ring inward by `radial` and up by `axial`, lowers the
//   top cap by `axial`, and shrinks the sphere by radial + axial. Because rho is non-decreasing,
//   the result moved by any vector with horizontal-to-axis part <= radial and axial part <= axial
//   stays inside the original body.
//
// Swept ray interval (SweptBody)
//   For a body posed with tip P0 and unit axis a, translated by d (tip P0 + t d, t in [0, 1]),
//   rayInterval(p) returns the set of z where the vertical line through p meets the swept solid.
//   The swept solid of a convex body is convex, so that set is one interval, and its ends lie on
//   (a) the body at t = 0 or t = 1, or (b) the sweep of the body's shadow boundary (points whose
//   normal cone holds a direction perpendicular to d). Candidates, all closed form:
//     - each frustum side at t = 0 and t = 1 (a quadratic in z);
//     - each ring swept along d (A cos phi + B sin phi = C, solved with one sqrt);
//     - each frustum's two silhouette generators swept along d (a 2x2 linear solve);
//     - each cap swept along d (a quadratic in t; covers caps parallel to d);
//     - the sphere at t = 0 and t = 1, and the cylinder of its centre path.
//   Each candidate (z, t) is then *verified*: the point (p, z) - P0 - t d must lie inside the
//   verification body, a less-eroded copy (dexel_stock uses margins m and m/2). Only verified
//   candidates count, and the result is [min z, max z] over them. Every verified point is inside
//   the true swept solid, which is convex, so the returned interval is inside the true one
//   whatever the floating-point error (conservative); it equals the computed body's interval when
//   the extremes are found, which the candidate list guarantees away from exact degeneracies.
//   Degenerate pieces (a ring sweep containing the ray, a vertical generator plane, a cap parallel
//   to the ray) are skipped: their extremes lie on their own boundaries, which are other
//   candidates.
//
// Rays run along +z here. The X and Y grids of a full tri-dexel model (M4) reuse this by
// permuting coordinates (x, y, z) -> (y, z, x) or (z, x, y) for the pose before calling.
//
// Determinism: IEEE basic operations and sqrt only; fixed evaluation order.
#pragma once

#include <memory>
#include <vector>

#include "engine/types/box.h"
#include "engine/types/result.h"
#include "engine/types/tool.h"
#include "engine/types/vec.h"

namespace cam::stock::dexel {

struct Ring {
  double rho = 0.0;
  double h = 0.0;
};

struct ProfileBody {
  std::vector<Ring> rings;  // >= 2 rings, h strictly increasing, rho >= 0 non-decreasing
  bool hasSphere = false;
  double sphereH = 0.0;     // centre on the axis
  double sphereR = 0.0;
  // Rings [0, fineEnd] form a fine polyline (a bull corner) when fineEnd >= 2: SweptBody bounds
  // those pieces by one outer cylinder and evaluates them only where it could matter (speed).
  int fineEnd = 0;
  bool empty() const { return rings.size() < 2 && !hasSphere; }
  // Membership of a point given in the tool frame as (h, radial^2).
  bool contains(double h, double radial2) const;
};

struct CutterBodies {
  ProfileBody cutter;       // removes material
  ProfileBody shank;        // checked only (may be empty)
  ProfileBody holder;       // checked only (may be empty)
  double cuttingLength = 0.0;
};

// Builds the bodies for `tool` (see the header comment). kInvalidArgument for a tool the rules
// cannot represent conservatively (non-positive diameter, a cone tool without a tip angle in
// (0, pi), a ball or bull whose cutting length is shorter than its end).
Result<CutterBodies> cutterBodies(const ToolAssembly& tool, double cornerTolerance);

ProfileBody erode(const ProfileBody& body, double radial, double axial);

// A body posed and translated; see the header comment.
class SweptBody {
 public:
  // `compute` is the body whose surfaces give the candidates, `verify` a body that contains it
  // (by a margin larger than the floating-point error). `axis` must be a unit vector.
  SweptBody(const ProfileBody& compute, const ProfileBody& verify, Vec3 tipStart, Vec3 move, Vec3 axis);

  bool empty() const { return empty_; }
  // XY and Z bounds of the swept compute body (slightly padded).
  const Box3& bounds() const { return bounds_; }
  // True and [lo, hi] if the vertical line through (x, y) meets the swept body.
  bool rayInterval(double x, double y, double& lo, double& hi) const;
  // False only if the line through (x, y) surely misses (XY distance to the swept axis exceeds
  // the largest radius); rayInterval() starts with it.
  bool mayHit(double x, double y) const;
  // A lower bound on every z where the line through (x, y) meets the swept body (from the axis
  // height the line can reach; bounds().min.z when the axis does not rise). Rays whose material
  // lies wholly below it are skipped by the caller.
  double zLowerBound(double x, double y) const;

 private:
  struct RingData {
    Vec3 centre;           // at t = 0
    double rho;
    double A, B, M2;       // rim sweep coefficients (A cos + B sin = C)
  };
  struct Generator {
    bool valid = false;
    Vec3 g0, g;            // G(h) = g0 + h g at t = 0
    double h0, h1, det;
  };
  struct Frustum {
    double h0, h1, rho0, k;
    Generator gen[2];
  };
  struct Cap {
    Vec3 centre;           // at t = 0
    double rho;
  };

  void pieces(double x, double y, std::size_t f0, std::size_t f1, std::size_t r0, std::size_t r1, double& lo,
              double& hi, bool& any) const;
  void sphereAndCaps(double x, double y, double& lo, double& hi, bool& any) const;
  void staticFrustum(const Frustum& f, Vec3 tip, double t, double x, double y, double& lo, double& hi,
                     bool& any) const;
  void consider(double x, double y, double z, double t, double& lo, double& hi, bool& any) const;

  ProfileBody verify_;
  bool empty_ = false;
  Vec3 p0_, d_, a_, e1_, e2_;
  double dxy2_ = 0.0;
  std::vector<RingData> rings_;
  std::vector<Frustum> frusta_;
  std::vector<Cap> caps_;
  bool sphere_ = false;
  Vec3 sphereC0_;
  double sphereR_ = 0.0;
  Box3 bounds_;
  Vec2 par0_, paru_, parv_;
  double parReach_ = 0.0;
  double hMin_ = 0.0, side_ = 0.0;
  Vec2 sideDir_;
  std::size_t fine_ = 0;
  std::shared_ptr<const SweptBody> outer_;
};

// The body cut off at height h (a new top cap there); empty if h is at or below its bottom.
// Used to drop the part of a tool that lies wholly above the stock (it cannot remove anything).
ProfileBody truncate(const ProfileBody& body, double h);

}  // namespace cam::stock::dexel
