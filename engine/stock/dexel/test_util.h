// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
// Test helpers for package V12: tools, a seeded generator, and an independent brute-force swept
// interval (membership sampling and bisection, no shared candidate code) for property tests.
#pragma once

#include <cstdint>

#include "engine/stock/dexel/dexel_stock.h"
#include "engine/stock/dexel/tool_body.h"
#include "engine/types/tool.h"
#include "engine/types/toolpath.h"

namespace cam::stock::dexel::testutil {

ToolAssembly flat(double diameter, double flute = 22.0);
ToolAssembly ball(double diameter, double flute = 22.0);
ToolAssembly bull(double diameter, double corner, double flute = 22.0);
ToolAssembly chamfer(double diameter, double tipDiameter, double tipAngleDeg, double flute = 22.0);
// Holder of the given radius and length, stickOut above the tip.
ToolAssembly withHolder(ToolAssembly t, double stickOut, double holderRadius, double holderLength);

Toolpath line(Vec3 a, Vec3 b, MoveType type = MoveType::kCutting);
double top(const DexelStock& s, SnapshotId id, Vec2 p);

// splitmix64: same sequence on every platform.
struct Rng {
  std::uint64_t state;
  std::uint64_t next();
  double uniform(double lo, double hi);  // [lo, hi)
};

// Membership of point x in body b posed with tip `tip` and unit axis a.
bool insideBody(const ProfileBody& b, Vec3 tip, Vec3 a, Vec3 x);
// Smallest violation over t in [0, 1] of point x by the swept body: <= 0 means x is inside.
// Per piece (sphere; frustum stack) the violation max(h0 - h, h - h1, radial - rho(h)) is convex
// in t (rho concave, extended linearly), so golden-section search finds its minimum.
double sweptViolation(const ProfileBody& b, Vec3 p0, Vec3 d, Vec3 a, Vec3 x);
// [lo, hi] of the vertical line through (x, y) inside the body swept from tip p0 by d.
// Independent of SweptBody: z scan at 0.01 mm plus bisection per t, t scan plus golden section
// (lo(t) is convex for a convex body). False if the scan finds no point.
bool bruteInterval(const ProfileBody& b, Vec3 p0, Vec3 d, Vec3 a, double x, double y, double& lo, double& hi);

}  // namespace cam::stock::dexel::testutil
