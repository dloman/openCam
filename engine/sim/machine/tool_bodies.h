// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
//
// Package V4: the tool assembly as three solids of revolution for the CollisionWorld
// (RFC 0008 kRevolved profiles), in the tool frame: origin at the tool tip, +z from the tip
// toward the spindle (profile point x = radius, y = height above the tip).
//
//   flutes  the cutting length: cutter shape from the tip up to fluteLength. Ball and bull
//           corners are polylines CIRCUMSCRIBED about the true arc (contain it); drill, spot
//           drill and chamfer tips are exact cones; taps, thread mills and face mills are
//           cylinders at the nominal diameter.
//   shank   above the flutes, radius shankDiameter / 2 (the cutter radius if no shank
//           diameter), up to the holder: max(stickOut, gaugeLength - lowest holder point).
//           Absent when the flutes reach that height. Any neck is covered by the shank radius
//           (conservative when the neck is thinner).
//   holder  the holder profile, (radius, distance below the gauge line) -> (radius,
//           gaugeLength - distance).
//
// erodeProfile() makes the smaller solid used against the height-map stock (see machine_sim.h,
// "Stock contacts"): the profile shifted inward by `radial` (clipped at the axis) and up by
// `up`. For profiles whose radius grows monotonically with height (every cutter), the eroded
// solid's lowest point at radial distance d is the true solid's lowest point at d + radial,
// raised by `up`.
#pragma once

#include <optional>
#include <string>
#include <vector>

#include "engine/types/mesh.h"
#include "engine/types/result.h"
#include "engine/types/tool.h"
#include "engine/types/vec.h"

namespace cam::sim::machine {

// Largest distance (mm) a circumscribed ball / bull corner polyline stands outside the arc.
inline constexpr double kCornerPolylineOversize = 0.005;

struct ToolProfiles {
  std::vector<Vec2> flutes;
  std::optional<std::vector<Vec2>> shank;  // nullopt: no shank between flutes and holder
  std::vector<Vec2> holder;
  double gaugeLength = 0.0;                // tip below gauge line, mm
};

// kInvalidArgument if the assembly lacks what the bodies need (diameter, flute length, gauge
// length, a holder profile of at least two points with radius >= 0 and distance in
// [0, gaugeLength]).
Result<ToolProfiles> toolProfiles(const ToolAssembly& tool);

// Profile moved inward by `radial` and up by `up` (see the header comment). kInvalidArgument
// if nothing of the profile is left outside the axis.
Result<std::vector<Vec2>> erodeProfile(const std::vector<Vec2>& profile, double radial, double up);

// A boring bar's insert with the spindle stopped (machine_sim.h, "Boring bars"), in the tool
// frame, pointing along local +x before it is turned by `direction` (radians, about +z): the
// prism over {x >= radial, |y| <= halfWidth - radial, x^2 + y^2 <= (reach - radial)^2}, from
// z = up to z = height + up. With radial = up = 0 it is the region the insert may occupy: from
// the spindle axis (joined to the bar) out to the circle its cutting edge sweeps, insert width
// across, insert height up from the tip. Against the stock, radial and up are the erosion of
// erodeProfile (eroding an intersection is intersecting the erosions, and a box erodes by
// moving its sides in). The outer arc is a polyline circumscribed about the true arc (at most
// kCornerPolylineOversize outside it), so the prism contains the region. Closed and outward
// oriented. kInvalidArgument if nothing is left (halfWidth - radial <= 0, or the width does not
// fit inside the eroded circle).
Result<Mesh> insertMesh(double reach, double halfWidth, double height, double radial, double up, double direction);

}  // namespace cam::sim::machine
