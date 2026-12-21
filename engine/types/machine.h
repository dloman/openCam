// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
// Machine definition shared by posts and simulation.
//
// Frames and conventions
//   Machine frame: right-handed, fixed to the machine base, origin at machine zero (the
//   controller's G53 origin). mm, radians, mm/min, rad/min.
//   Home pose: every joint at 0, which is machine zero on every axis. All joint axes, origins,
//   body placements, the spindle, and the tool-change position are given in the machine frame
//   at the home pose (product-of-exponentials form): a link's pose is the product of its
//   ancestors' joint motions, root first, each taken in the home machine frame.
//   Joint direction: Joint::axis is the direction the link physically moves (linear) or turns
//   by the right-hand rule (rotary) when the program value of its address increases. A table
//   that moves -X when the program says +X has axis (-1, 0, 0). The definition, not the post
//   or the simulator, absorbs each builder's sign conventions.
#pragma once

#include <optional>
#include <string>
#include <vector>

#include "engine/types/frame.h"
#include "engine/types/mesh.h"
#include "engine/types/result.h"
#include "engine/types/vec.h"

namespace cam {

struct LinearAxisLimits {
  double min = 0.0;             // mm, machine coordinates
  double max = 0.0;
  double maxFeed = 0.0;         // mm/min
  double rapidRate = 0.0;       // mm/min
};

enum class JointType { kFixed, kLinear, kRotary };

struct Joint {
  JointType type = JointType::kFixed;
  Vec3 axis{0, 0, 1};           // unit; direction of travel (linear) or rotation axis (rotary)
  Vec3 origin;                  // rotary: a point on the axis, mm; unused otherwise
  double min = 0.0;             // mm (linear) or rad (rotary); ignored if continuous
  double max = 0.0;
  bool continuous = false;      // rotary only: no travel limits
  double maxFeed = 0.0;         // mm/min or rad/min; 0 = not checked
  double rapidRate = 0.0;       // mm/min or rad/min; 0 = not checked
};

// One rigid part of the machine. "base" is the root: it has no parent and a fixed joint.
struct Link {
  std::string name;             // unique, e.g. "base", "saddle", "table", "head", "trunnion"
  std::string parent;           // name of the parent link; empty only for "base"
  std::string address;          // program letter driving the joint: X Y Z A B C U V W;
                                // empty for fixed joints; unique among links
  Joint joint;
};

struct Spindle {
  std::string link;             // link that carries the spindle
  Vec3 gaugePoint;              // on the spindle face, mm
  Vec3 toolDirection{0, 0, -1}; // unit, from gauge point toward the tool tip
};

// Named kinematic types for inverse kinematics (TCP, tilted planes, 3+2 positioning).
// kUnspecified: forward kinematics only (simulation of programs that give every axis value).
enum class KinematicType {
  kUnspecified,
  kThreeAxis,                   // X Y Z only
  kFourAxisTable,               // X Y Z + one rotary on the workpiece side
  kTableTable,                  // two rotaries on the workpiece side (trunnion)
  kHeadHead,                    // two rotaries on the tool side
  kHeadTable,                   // one rotary on each side
};

// A solid part of the machine, carried by one link. Mesh coordinates are placed into the home
// machine frame by `placement`.
struct MachineBody {
  std::string name;             // unique, e.g. "table", "spindle_nose", "enclosure"
  std::string link;             // link that carries it
  Mesh mesh;                    // closed, outward oriented
  Frame placement;              // mesh coordinates -> machine frame at home
};

enum class ControllerFamily { kFanuc, kHaas, kLinuxCnc, kGrbl, kSiemens, kHeidenhain };

struct MachineCapabilities {
  std::vector<std::string> cycles;  // supported canned cycles, e.g. "G81", "G83", "G84"
  bool cutterCompensation = true;
  bool arcsIJKIncremental = true;
  double maxArcSweepRad = 0.0;      // 0 = unrestricted
  bool tiltedPlane = false;         // G68.2 or the control's equivalent
  bool toolCenterPoint = false;     // G43.4 or the control's equivalent
  bool inverseTimeFeed = false;     // G93
};

struct MachineDefinition {
  std::string name;
  ControllerFamily controller = ControllerFamily::kHaas;
  LinearAxisLimits x, y, z;
  double maxSpindleRpm = 0.0;
  int toolCapacity = 0;
  MachineCapabilities capabilities;

  // Kinematics and geometry. Empty for a definition that only drives a 3-axis post.
  std::vector<Link> links;              // definition order; parents need not come first
  Spindle spindle;
  std::string workpieceLink;            // link the fixtures, stock, and part are mounted on
  KinematicType kinematicType = KinematicType::kUnspecified;
  std::vector<MachineBody> bodies;      // definition order
  std::optional<Vec3> toolChangePosition;  // machine coordinates of X/Y/Z at a tool change
};

// Checks the rules in this header. Empty `links` passes (3-axis post only). Otherwise:
//   exactly one root, named "base", with a fixed joint; every parent exists; no cycles;
//   names and addresses unique; addresses only on non-fixed joints; unit axes; min <= max
//   on limited joints; `continuous` only on rotary joints; spindle.link and workpieceLink
//   exist and differ; the joints addressed X/Y/Z are linear and agree with `x`, `y`, `z`
//   (limits and rates); every body's link exists and its mesh is structurally valid;
//   if kinematicType is not kUnspecified, the tree matches it (rotaries on the stated sides
//   of the path from spindle.link to workpieceLink, X/Y/Z present).
// Returns kInvalidArgument naming the first broken rule.
Status validate(const MachineDefinition& machine);

// True if the definition carries enough to simulate: links given and validate() passes.
bool hasKinematics(const MachineDefinition& machine);

}  // namespace cam
