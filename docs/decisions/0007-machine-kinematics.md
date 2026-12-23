# 0007 Machine kinematics and geometry in MachineDefinition

Status: accepted. Date: 2026-12-18 (revised 2026-12-21: general link tree instead of two fixed
chains, at the founder's request). Author: Claude Code session, for the founder. Accepted by the
founder 2026-12-21.

## Problem

Machine simulation of posted code (task V4; priority 1 for the shop's Haas under decision 0009)
has to pose the machine at every move and check its parts for contact. Reference/13 §4 and
reference/12 §5 require the simulator and the post to read **the same** machine definition, so the
post's rotary solution and the simulator's model cannot disagree.

`engine/types/machine.h` holds only what posts needed through M2: X/Y/Z travel and rates,
spindle limit, tool capacity, cycles. The simulator also needs:

- every moving axis (linear or rotary): direction, pivot, travel, rates, continuous or not;
- what carries what: which axes move the workpiece and which move the tool, for any layout
  (VMC, trunnion, head-head, head-table, quill, and later mill-turn with turrets and a
  sub-spindle);
- where the spindle gauge line is and which way the tool points; where the workpiece is mounted;
- the machine's solid parts (table, trunnion, head, spindle nose, enclosure), each attached to
  one moving part;
- the tool-change position.

## Proposal

Describe the machine as a **tree of links joined by joints** (as in robotics: URDF, product of
exponentials). Forward kinematics is a walk from the root to a link, which is the same work for
any tree, so the general form costs little more than fixed chains and covers mill-turn (R4)
without another RFC. Inverse kinematics is **not** general: it is solved per named kinematic type
(the same types controls support for TCP and tilted planes), and the type is checked against the
tree.

Additive change: every existing field keeps its name, meaning, and default, so existing callers
compile and behave the same. Header diff (`engine/types/machine.h`):

```diff
 // SPDX-License-Identifier: AGPL-3.0-or-later
 // Copyright (C) 2026 The cam contributors
-// Machine definition shared by posts and simulation (subset needed through M2).
+// Machine definition shared by posts and simulation.
+//
+// Frames and conventions
+//   Machine frame: right-handed, fixed to the machine base, origin at machine zero (the
+//   controller's G53 origin). mm, radians, mm/min, rad/min.
+//   Home pose: every joint at 0, which is machine zero on every axis. All joint axes, origins,
+//   body placements, the spindle, and the tool-change position are given in the machine frame
+//   at the home pose (product-of-exponentials form): a link's pose is the product of its
+//   ancestors' joint motions, root first, each taken in the home machine frame.
+//   Joint direction: Joint::axis is the direction the link physically moves (linear) or turns
+//   by the right-hand rule (rotary) when the program value of its address increases. A table
+//   that moves -X when the program says +X has axis (-1, 0, 0). The definition, not the post
+//   or the simulator, absorbs each builder's sign conventions.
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
 
+enum class JointType { kFixed, kLinear, kRotary };
+
+struct Joint {
+  JointType type = JointType::kFixed;
+  Vec3 axis{0, 0, 1};           // unit; direction of travel (linear) or rotation axis (rotary)
+  Vec3 origin;                  // rotary: a point on the axis, mm; unused otherwise
+  double min = 0.0;             // mm (linear) or rad (rotary); ignored if continuous
+  double max = 0.0;
+  bool continuous = false;      // rotary only: no travel limits
+  double maxFeed = 0.0;         // mm/min or rad/min; 0 = not checked
+  double rapidRate = 0.0;       // mm/min or rad/min; 0 = not checked
+};
+
+// One rigid part of the machine. "base" is the root: it has no parent and a fixed joint.
+struct Link {
+  std::string name;             // unique, e.g. "base", "saddle", "table", "head", "trunnion"
+  std::string parent;           // name of the parent link; empty only for "base"
+  std::string address;          // program letter driving the joint: X Y Z A B C U V W;
+                                // empty for fixed joints; unique among links
+  Joint joint;
+};
+
+struct Spindle {
+  std::string link;             // link that carries the spindle
+  Vec3 gaugePoint;              // on the spindle face, mm
+  Vec3 toolDirection{0, 0, -1}; // unit, from gauge point toward the tool tip
+};
+
+// Named kinematic types for inverse kinematics (TCP, tilted planes, 3+2 positioning).
+// kUnspecified: forward kinematics only (simulation of programs that give every axis value).
+enum class KinematicType {
+  kUnspecified,
+  kThreeAxis,                   // X Y Z only
+  kFourAxisTable,               // X Y Z + one rotary on the workpiece side
+  kTableTable,                  // two rotaries on the workpiece side (trunnion)
+  kHeadHead,                    // two rotaries on the tool side
+  kHeadTable,                   // one rotary on each side
+};
+
+// A solid part of the machine, carried by one link. Mesh coordinates are placed into the home
+// machine frame by `placement`.
+struct MachineBody {
+  std::string name;             // unique, e.g. "table", "spindle_nose", "enclosure"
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
+  // Kinematics and geometry. Empty for a definition that only drives a 3-axis post.
+  std::vector<Link> links;              // definition order; parents need not come first
+  Spindle spindle;
+  std::string workpieceLink;            // link the fixtures, stock, and part are mounted on
+  KinematicType kinematicType = KinematicType::kUnspecified;
+  std::vector<MachineBody> bodies;      // definition order
+  std::optional<Vec3> toolChangePosition;  // machine coordinates of X/Y/Z at a tool change
 };
+
+// Checks the rules in this header. Empty `links` passes (3-axis post only). Otherwise:
+//   exactly one root, named "base", with a fixed joint; every parent exists; no cycles;
+//   names and addresses unique; addresses only on non-fixed joints; unit axes; min <= max
+//   on limited joints; `continuous` only on rotary joints; spindle.link and workpieceLink
+//   exist and differ; the joints addressed X/Y/Z are linear and agree with `x`, `y`, `z`
+//   (limits and rates); every body's link exists and its mesh is structurally valid;
+//   if kinematicType is not kUnspecified, the tree matches it (rotaries on the stated sides
+//   of the path from spindle.link to workpieceLink, X/Y/Z present).
+// Returns kInvalidArgument naming the first broken rule.
+Status validate(const MachineDefinition& machine);
+
+// True if the definition carries enough to simulate: links given and validate() passes.
+bool hasKinematics(const MachineDefinition& machine);
 
 }  // namespace cam
```

A new `engine/types/machine.cc` holds `validate` and `hasKinematics`, added to the `types`
target's `srcs`.

### Examples

The shop's Haas VMC (table moves X and Y, head moves Z; the table moves opposite to the program's
X and Y, so the tool moves + relative to the part):

```text
base                       fixed
├── saddle   (Y) linear    axis (0,-1,0)
│   └── table (X) linear   axis (-1,0,0)    <- workpieceLink
└── head     (Z) linear    axis (0,0,1)     <- spindle.link
kinematicType = kThreeAxis
```

A trunnion 5-axis (reference/12 §5):

```text
base ── saddle (Y) ── table_x (X) ── cradle (A, rotary, axis (1,0,0), origin pivot)
                                         └── platter (C, rotary, continuous)  <- workpieceLink
base ── head (Z)                                                       <- spindle.link
kinematicType = kTableTable
```

Mill-turn (R4, for illustration only; turrets and channels still need their own design):
several tool-side subtrees (B-axis head, lower turret) and two workpiece links (main and
sub-spindle). The tree holds them; picking the active spindle and workpiece per channel is R4 work.

### Rules

- **Additive and optional.** A definition with no links is today's definition. Posts and feeds
  code keep working without change.
- **One source.** Posts read joints and the kinematic type from the same struct the simulator
  uses. The post must not carry its own copy of pivots or travel.
- **Forward kinematics is general, inverse kinematics is per type.** `engine/sim/machine` (V4)
  computes link poses for any valid tree. Inverse kinematics for `kFourAxisTable`, `kTableTable`,
  `kHeadHead`, and `kHeadTable` is closed-form per type, in V4 and in the post runtime's Python
  helpers, both checked against the same fixture poses. A tree with `kUnspecified` can be
  simulated from axis values but cannot be posted for TCP or tilted planes.
- **No I/O in types.** `MachineBody::mesh` is loaded data. Reading a machine file (format in
  `docs/formats/machine.md`: YAML adapting reference/12 §5 to links, meshes as STL beside it) is
  done by V7's loader.
- **Determinism.** All collections are vectors in definition order; tree walks visit children in
  definition order; nothing is keyed by an unordered container.

## Affected fakes and conformance suites

- `engine/fixtures`: `genericHaasVmc()` gains the VMC tree above, spindle gauge point, workpiece
  link, `kThreeAxis`, and box bodies for table and spindle nose. New `genericTrunnionAC()` with
  the trunnion tree (A -120..30 deg, C continuous, pivot 150 mm below the table top, as in
  reference/12 §5), `kTableTable`.
- `FakePostRuntime`: no change (it ignores the machine).
- `WasmtimePostRuntime`: `machineJson()` adds `links`, `spindle`, `workpiece_link`,
  `kinematic_type`, `tool_change_position`, and the three new capabilities. Bodies are not sent
  (posts do not need meshes). Fields are additive, so the protocol version stays; posts ignore
  unknown keys.
- `post_runtime_conformance`: new case: the machine JSON a post receives round-trips the new
  fields for `genericTrunnionAC()`.
- `types_test`: `validate()` cases for every rule, positive and negative (cycle, two roots,
  missing parent, duplicate address, X joint disagreeing with `x`, type mismatch such as a
  rotary on the tool side for `kTableTable`); both fixtures pass.
- `engine/tools/feeds.cc`: no change (reads `maxSpindleRpm` and axis feeds only).

## Alternatives considered

- **Two fixed chains (workpiece side, tool side) over named axes.** The first draft of this RFC.
  Covers VMCs, trunnions, head-head, and head-table machines, but not mill-turn (several tool
  sides, two spindles) or extra axes without special cases. The founder judged the general tree
  barely harder, which holds: only validation grows, and inverse kinematics is per type either
  way.
- **General numeric inverse kinematics.** Would let any tree do TCP, but solutions can be many or
  none, and controls only support named types anyway. Closed form per type is exact and
  reviewable.
- **Drop `x`, `y`, `z` and read limits only from joints.** Cleaner but breaks every post and the
  feeds code. Keeping both, with `validate()` requiring agreement, costs one check.
- **Per-link local frames (URDF style) instead of home-frame axes.** Equivalent; home-frame
  axes are easier to write from a machine drawing and to check by eye.
- **Store mesh file paths instead of meshes.** Keeps the struct small but puts file I/O behind
  a type; loading belongs to the caller.

## Decision

Accepted by the founder on 2026-12-21, as revised (general link tree).
