// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
// CLData: the machine-independent toolpath stream between operations and posts.
// Version 1. Any change to these records bumps kCLDataVersion and needs an RFC.
//
// Conventions
//   Positions: setup (WCS) frame, tool tip center, mm. Feeds mm/min. Angles radians.
//   A stream starts with ProgramStart and ends with ProgramEnd; motion records appear only
//   inside SectionStart ... SectionEnd. Every section has exactly one ToolChange before motion.
#pragma once

#include <iosfwd>
#include <string>
#include <variant>
#include <vector>

#include "engine/types/result.h"
#include "engine/types/tool.h"
#include "engine/types/toolpath.h"
#include "engine/types/vec.h"

namespace cam::cldata {

inline constexpr int kCLDataVersion = 1;

struct ProgramStart {
  std::string programName;       // e.g. "1001"
  std::string comment;
  bool metric = true;            // output units requested by the user (engine is always mm)
};
struct SectionStart {
  std::string operationId;
  std::string operationName;
  std::string workOffset = "G54";
  Plane plane = Plane::kXY;
};
struct ToolChange {
  int toolNumber = 0;
  int lengthOffset = 0;
  int diameterOffset = 0;
  std::string description;
  Cutter cutter;
};
struct Spindle {
  double rpm = 0.0;
  bool clockwise = true;
};
struct CoolantRecord {
  Coolant mode = Coolant::kOff;
};
struct Rapid {
  Vec3 to;
};
struct Linear {
  Vec3 to;
  double feed = 0.0;
  MoveType type = MoveType::kCutting;
};
struct Circular {
  Vec3 to;
  Vec3 center;
  Plane plane = Plane::kXY;
  bool ccw = true;
  int turns = 0;
  double feed = 0.0;
  MoveType type = MoveType::kCutting;
};

enum class CycleType { kDrill, kDrillDwell, kPeckFull, kPeckChipBreak, kTapRight, kTapLeft, kBoreFeedOut };

struct Cycle {
  CycleType type = CycleType::kDrill;
  double clearanceZ = 0.0;       // initial level (G98 return)
  double retractZ = 0.0;         // R plane
  double bottomZ = 0.0;          // final depth (tip)
  double peck = 0.0;             // Q, 0 if unused
  double dwell = 0.0;            // seconds
  double feed = 0.0;             // mm/min (taps: pitch * rpm)
  bool returnToClearance = true; // G98 (true) or G99 (false) between points
  std::vector<Vec2> points;      // hole positions in WCS XY
};
struct Dwell {
  double seconds = 0.0;
};
struct Comment {
  std::string text;
};
struct SectionEnd {};
struct ProgramEnd {};

using Record = std::variant<ProgramStart, SectionStart, ToolChange, Spindle, CoolantRecord, Rapid,
                            Linear, Circular, Cycle, Dwell, Comment, SectionEnd, ProgramEnd>;

using Stream = std::vector<Record>;

// Structural validation of the conventions above. Returns the first violation.
Status validate(const Stream& stream);

// Port: CLData serialization (package O1 implements JSON Lines). Fakes are not needed:
// packages use fixture streams from engine/fixtures directly.
class Codec {
 public:
  virtual ~Codec() = default;
  virtual Status write(const Stream& stream, std::ostream& out) const = 0;
  virtual Result<Stream> read(std::istream& in) const = 0;
};

}  // namespace cam::cldata
