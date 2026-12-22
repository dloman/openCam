// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
//
// Package V4: geometry of the umbrella tool changer check (machine_sim.h, "Tool changer").
// Safety-critical: the envelope must CONTAIN everything the carousel and the tools hanging in it
// can occupy while it slides in, turns, and slides out at M06.
//
//   envelopeMesh  a closed, outward-oriented convex prism over the "stadium" swept by a disc of
//                 `radius` whose centre moves on the straight segment a..b (the carousel slide),
//                 from zLow to zHigh. Each circle is replaced by a regular 32-gon CIRCUMSCRIBED
//                 about it (vertices at radius / cos(pi / 32)), and the prism is the convex hull
//                 of the two polygons: it contains the swept disc, which is the convex hull of
//                 the two circles.
//   boxDistance   Euclidean distance between two axis-aligned boxes (0 when they overlap); a
//                 lower bound on the distance between any solids inside them.
#pragma once

#include "engine/types/box.h"
#include "engine/types/mesh.h"
#include "engine/types/result.h"
#include "engine/types/vec.h"

namespace cam::sim::machine {

inline constexpr int kChangerPolygonSides = 32;

struct ChangerEnvelope {
  Vec2 a, b;            // disc centre at both ends of the slide (machine X/Y)
  double radius = 0.0;  // disc radius, > 0
  double zLow = 0.0, zHigh = 0.0;   // zLow < zHigh
};

// kInvalidArgument for a non-positive radius, zLow >= zHigh, or non-finite values.
Result<Mesh> envelopeMesh(const ChangerEnvelope& e);

double boxDistance(const Box3& p, const Box3& q);

}  // namespace cam::sim::machine
