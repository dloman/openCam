// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
// Tool, holder, and cutting data definitions shared by operations, simulation, and posts.
#pragma once

#include <string>
#include <vector>

#include "engine/types/ids.h"
#include "engine/types/vec.h"

namespace cam {

enum class CutterShape {
  kFlat,
  kBall,
  kBull,        // flat with corner radius
  kChamfer,     // cone with flat tip
  kSpotDrill,
  kDrill,
  kTap,
  kThreadMill,
  kFaceMill,
};

// Cutting geometry. Lengths in mm, angles in radians.
struct Cutter {
  CutterShape shape = CutterShape::kFlat;
  double diameter = 0.0;
  double cornerRadius = 0.0;    // bull nose r; ball uses diameter/2
  double tipDiameter = 0.0;     // chamfer / spot tools
  double tipAngle = 0.0;        // included angle for drills, spot drills, chamfers
  double fluteLength = 0.0;
  double shoulderLength = 0.0;
  double shankDiameter = 0.0;
  double overallLength = 0.0;
  int flutes = 0;
  double threadPitch = 0.0;     // taps, thread mills
};

// Holder as a revolved profile: (z above gauge line downward offset, radius) points from the
// gauge line toward the tool tip. Used for collision checks.
struct Holder {
  std::string name;
  std::vector<Vec2> profile;    // x = radius, y = distance below gauge line (>= 0)
};

struct ToolAssembly {
  Cutter cutter;
  Holder holder;
  double stickOut = 0.0;        // tip below holder nose, mm
  double gaugeLength = 0.0;     // tip below gauge line, mm
};

enum class Coolant { kOff, kFlood, kMist, kAir, kThroughTool };

struct CuttingData {
  std::string materialGroup;    // e.g. "ISO-N aluminum"
  double surfaceSpeed = 0.0;    // Vc, m/min
  double feedPerTooth = 0.0;    // fz, mm
  double feedPerRev = 0.0;      // fn, mm/rev (drills, taps)
  double maxRadialRatio = 0.0;  // ae/D
  double maxAxialRatio = 0.0;   // ap/D
  Coolant coolant = Coolant::kFlood;
};

struct Tool {
  ToolId id;
  std::string description;
  int number = 0;               // T number
  int lengthOffset = 0;         // H register
  int diameterOffset = 0;       // D register
  ToolAssembly assembly;
  std::vector<CuttingData> cuttingData;
};

}  // namespace cam
