// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
// Engine-internal toolpaths (before CLData). Positions are in the setup (WCS) frame,
// tool tip center, millimetres. Feeds in mm/min; 0 feed means "use the rapid rate".
#pragma once

#include <variant>
#include <vector>

#include "engine/types/vec.h"

namespace cam {

enum class MoveType {
  kRapid,      // G0
  kCutting,    // primary cutting feed
  kLeadIn,
  kLeadOut,
  kRamp,
  kPlunge,
  kLink,       // feed move between passes while staying down
  kRetract,    // feed or rapid move away from the part
};

enum class Plane { kXY, kXZ, kYZ };

struct LinearMove {
  Vec3 to;
  double feed = 0.0;
  MoveType type = MoveType::kCutting;
};

// Circular or helical move in `plane`. For XY: center.z is ignored; z changes linearly
// from the previous position to to.z (helix). `turns` adds full extra revolutions.
struct ArcMove {
  Vec3 to;
  Vec3 center;
  Plane plane = Plane::kXY;
  bool ccw = true;
  int turns = 0;
  double feed = 0.0;
  MoveType type = MoveType::kCutting;
};

using Move = std::variant<LinearMove, ArcMove>;

// A contiguous cutting pass produced by a strategy, before linking.
// Linking (engine/linking) joins passes with entries, exits, and links.
struct CutPass {
  std::vector<Move> moves;  // first move's start is `start`
  Vec3 start;
  bool closed = false;      // pass returns to its start (e.g. a contour loop)
};

struct RawPasses {
  std::vector<CutPass> passes;
};

struct ToolpathStats {
  double cuttingLength = 0.0;   // mm
  double rapidLength = 0.0;     // mm
  double estimatedTime = 0.0;   // s, programmed-feed estimate only
};

// Fully linked toolpath for one operation.
struct Toolpath {
  Vec3 start;                   // position before the first move (after tool change)
  std::vector<Move> moves;
  ToolpathStats stats;
};

}  // namespace cam
