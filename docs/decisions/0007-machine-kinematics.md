# 0007 Machine kinematics and geometry in MachineDefinition

Status: proposed. Date: 2026-12-18. Author: Claude Code session, for the founder.

## Problem

Machine simulation of posted code (task V4, release R3) has to pose the machine at every move
and check its parts for contact. Reference/13 §4 and reference/12 §5 require the simulator and
the post to read **the same** machine definition, so the post's rotary solution and the
simulator's model cannot disagree.

`engine/types/machine.h` holds only what posts needed through M2: X/Y/Z travel and rates,
spindle limit, tool capacity, cycles. The simulator also needs:

- rotary axes (direction, pivot, travel, continuous or not, maximum rate);
- which axes carry the workpiece and which carry the tool (the kinematic chains), so a 3+2
  trunnion and a head-head machine are told apart;
- where the spindle gauge line is and which way the tool points;
- the machine's solid parts (table, trunnion, head, spindle nose, enclosure), each attached to
  one link of a chain;
- the tool-change position, so moves to it are checked too.

The 3-axis post and the posted-program checks (V3) also gain from a real machine origin and
gauge line: V3's axis-limit check needs both.

## Proposal

Additive change: every existing field keeps its name, meaning, and default, so existing
callers compile and behave the same. Header diff (`engine/types/machine.h`):

```diff
 // SPDX-License-Identifier: AGPL-3.0-or-later
 // Copyright (C) 2026 The cam contributors
-// Machine definition shared by posts and simulation (subset needed through M2).
+// Machine definition shared by posts and simulation.
+//
+// Frames and conventions
+//   Machine frame: right-handed, origin at machine zero (the controller's G53 origin), X/Y/Z
+//   along the linear axes. All positions in mm, all angles in radians, rates in mm/min or
+//   rad/min.
+//   Home pose: every axis at 0. Axis directions, pivots, body placements, and the spindle are
+//   given in the machine frame at the home pose.
+//   Linear axis positions are machine coordinates of the tool's gauge point relative to the
+//   table, as the controller displays them. Which side physically moves is given by the chains.
+//   Positive rotation follows the right-hand rule about RotaryAxis::direction. Builders differ;
+//   the definition, not the post, absorbs that difference.
 #pragma once
 
 #include <optional>
 #include <string>
 #include <vector>
 
+#include "engine/types/frame.h"
+#include "engine/types/mesh.h"
+#include "engine/types/result.h"
+#include "engine/types/vec.h"
+
 namespace cam {
 
 struct LinearAxisLimits {
   double min = 0.0;             // mm, machine coordinates
   double max = 0.0;
   double maxFeed = 0.0;         // mm/min
   double rapidRate = 0.0;       // mm/min
 };
 
+struct RotaryAxis {
+  std::string name;             // "A", "B", or "C" as written in the program
+  Vec3 direction{0, 0, 1};      // unit axis in the machine frame at home
+  Vec3 pivot;                   // a point on the axis, machine frame at home, mm
+  bool continuous = false;      // true: no travel limits (min/max ignored)
+  double min = 0.0;             // rad
+  double max = 0.0;             // rad
+  double maxRate = 0.0;         // rad/min; 0 = not checked
+};
+
+// A link is "base", one of "X", "Y", "Z", or a RotaryAxis::name. Chains list links from the
+// base outward. Every axis appears in exactly one chain.
+struct KinematicChains {
+  std::vector<std::string> workpiece;  // e.g. {"base", "Y", "X", "A", "C"}: table side
+  std::vector<std::string> tool;       // e.g. {"base", "Z"}: spindle side
+};
+
+struct Spindle {
+  Vec3 gaugePoint;              // machine frame at home, on the spindle face, mm
+  Vec3 toolDirection{0, 0, -1}; // unit, from gauge point toward the tool tip, at home
+};
+
+// A solid part of the machine, carried by one link. Geometry is in the link's frame at home
+// (equal to the machine frame at home), placed by `placement`.
+struct MachineBody {
+  std::string name;             // unique, e.g. "table", "trunnion", "spindle_nose"
+  std::string link;             // link that carries it
+  Mesh mesh;                    // closed, outward oriented
+  Frame placement;              // mesh coordinates -> machine frame at home
+};
+
 enum class ControllerFamily { kFanuc, kHaas, kLinuxCnc, kGrbl, kSiemens, kHeidenhain };
 
 struct MachineCapabilities {
   std::vector<std::string> cycles;  // supported canned cycles, e.g. "G81", "G83", "G84"
   bool cutterCompensation = true;
   bool arcsIJKIncremental = true;
   double maxArcSweepRad = 0.0;      // 0 = unrestricted
+  bool tiltedPlane = false;         // G68.2 or the control's equivalent
+  bool toolCenterPoint = false;     // G43.4 or the control's equivalent
+  bool inverseTimeFeed = false;     // G93
 };
 
 struct MachineDefinition {
   std::string name;
   ControllerFamily controller = ControllerFamily::kHaas;
   LinearAxisLimits x, y, z;
   double maxSpindleRpm = 0.0;
   int toolCapacity = 0;
   MachineCapabilities capabilities;
+
+  // Kinematics and geometry (R3). Empty for a definition that only drives a 3-axis post.
+  std::vector<RotaryAxis> rotaryAxes;   // in program order, e.g. A then C
+  KinematicChains chains;               // empty = not given; simulation then refuses the machine
+  Spindle spindle;
+  std::vector<MachineBody> bodies;      // in definition order
+  std::optional<Vec3> toolChangePosition;  // machine coordinates of X/Y/Z for a tool change
 };
+
+// Checks the rules in this header: unique rotary and body names, names are A/B/C, unit
+// directions, min <= max for non-continuous axes, every axis in exactly one chain, chains start
+// at "base", every body's link exists, meshes structurally valid. Empty chains and bodies pass
+// (3-axis post only). Returns kInvalidArgument naming the first broken rule.
+Status validate(const MachineDefinition& machine);
+
+// True if the definition carries enough to simulate: chains given and validate() passes.
+bool hasKinematics(const MachineDefinition& machine);
 
 }  // namespace cam
```

A new `engine/types/machine.cc` holds `validate` and `hasKinematics`, added to the `types`
target's `srcs`.

Rules:
- **Additive and optional.** A definition with no rotary axes, chains, or bodies is today's
  definition. Posts and feeds code keep working without change.
- **One source.** Posts read rotary axes and chains from the same struct the simulator uses.
  The post must not carry its own copy of pivots or travel.
- **No I/O in types.** `MachineBody::mesh` is loaded data. Reading a machine file (format in
  `docs/formats/machine.md`, YAML following reference/12 §5, meshes as STL beside it) is done
  by a loader outside `engine/types/`, owned by a later card.
- **Determinism.** All collections are vectors in definition order; nothing is keyed by an
  unordered container.
- **Kinematics math is not in types.** Forward and inverse kinematics live in
  `engine/sim/machine` (V4) and, for posts, in the post runtime's Python helpers, both checked
  against the same fixture poses.

## Affected fakes and conformance suites

- `engine/fixtures`: `genericHaasVmc()` gains chains `{"base","Y","X"}` / `{"base","Z"}`, a
  spindle gauge point, and box meshes for table and spindle nose. New
  `genericTrunnionAC()` with A (tilting, -120..30 deg) and C (continuous) on the table, pivot
  150 mm below the table top, as in reference/12 §5.
- `FakePostRuntime`: no change (it ignores the machine).
- `WasmtimePostRuntime`: `machineJson()` adds `rotary_axes`, `chains`, `spindle`,
  `tool_change_position`, and the three new capabilities. Bodies are not sent (posts do not
  need meshes). Fields are additive, so the protocol version stays; posts ignore unknown keys.
- `post_runtime_conformance`: new case: the machine JSON a post receives round-trips the new
  fields for `genericTrunnionAC()`.
- `types_test`: `validate()` cases for every rule, positive and negative; both fixtures pass.
- `engine/tools/feeds.cc`: no change (reads `maxSpindleRpm` and axis feeds only).

## Alternatives considered

- **A full URDF-style link tree.** General (any number of chains, non-orthogonal linear
  axes), but no milling machine we target needs it, and every post and check would pay for the
  generality. Two chains over named axes cover VMCs, trunnions, head-head, and table-head
  machines; mill-turn (R4) will need a new RFC anyway for channels and turrets.
- **Linear axes as generic axes with directions.** Would allow non-orthogonal axes but breaks
  the existing `x`, `y`, `z` fields every post reads. Not worth it for machines we do not have.
- **Keep kinematics only in the simulator, posts keep their own.** Exactly the mismatch
  reference/12 warns about: a post bug in the rotary solution would be invisible to a
  simulator that shares its assumptions only by accident.
- **Store mesh file paths instead of meshes.** Keeps the struct small but puts file I/O
  behind a type; loading belongs to the caller.

## Decision

Pending founder review.
