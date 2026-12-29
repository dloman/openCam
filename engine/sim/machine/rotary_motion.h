// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
//
// Card V11 (RFC 0010 milestone M1): the machine model for machines with rotary joints, table
// side (table-table, 4th axis) or head side. Safety-critical: decides whether a motion that may
// turn a rotary axis can make contact or run past travel.
//
// What it does, per motion given in joint space (RotaryMotion):
//   1. Targets. Linear words are machine joint values (mm; the caller applies work offsets and
//      H, as V4 does). Rotary words are program angles in rad: incremental words add; absolute
//      words follow SimOptions::rotaryAxes[address].wrap (machine_sim.h). An unknown start
//      joint (NaN) is "cannot verify".
//   2. Travel. Every joint's end value against its limits (1e-9 tolerance); a continuous
//      rotary joint has none. A joint path that is monotone in every joint stays inside the
//      box of its ends, so the ends decide. Over-travel is kAxisOverTravel (error); the motion is
//      still swept.
//   3. Path (RFC 0010 2.3). Feed: one straight joint-space leg; every rotary joint it changes
//      needs interpolation kJointLinear, else "cannot verify". Rapid: a single moving axis has
//      one path; linear axes only: the straight and the dog-leg path are both swept (the 3-axis
//      rule); a rotary with any other axis: SimOptions::rapidPath (kUnset: "cannot verify";
//      kSynchronized: straight; kIndependentAxes: dog-leg from the joints' rapid rates, every
//      moving joint needs one, else "cannot verify").
//   4. Contact. Every body is placed by the kinematics (KinematicModel, V10 trig): machine
//      bodies on their links, fixtures and the stock on the workpiece link, the tool's flutes,
//      shank and holder (tool_bodies.h solids) on the spindle link. Each path is checked by
//      sweepJointPath (rotary_sweep.h: RFC 0010 2.1 bound, 2.2 rule, grown-box level 1) at
//      contact clearance extraClearance and near clearance nearMissClearance - 1e-6 +
//      extraClearance, with step min(rotaryStepBound, nearMissClearance).
//      Pairs: bodies on links that are rigidly connected (same link included) are never checked;
//      the tool never against the spindle link's bodies. Classification of a contact:
//        anything with a fixture ..................... kFixtureContact
//        anything with the stock ..................... kCannotVerify (see "Stock")
//        any other pair .............................. kMachineContact
//      a near miss (distance in (contact, near]) is kNearMiss (warning), except flutes vs stock
//      (cutting); an unresolved bound at the floor is kCannotVerify; a sample limit reached is
//      kCannotVerify. Body order in Issue::bodies: flutes, shank, holder, spindle body, machine
//      body, fixture, stock (the first is the one that moved into the other, for display).
//   Stock (fail closed). Stock removal under rotation and the stock in the workpiece frame are
//   cards V12/V13. Here the stock is a body that CONTAINS the material (the caller's
//   conservative mesh, e.g. the job's stock box): nothing within reach of it is proven clear,
//   but a contact with it may be with material already cut, and flutes in it on a feed are
//   cutting. So every contact (and every unresolved bound) involving the stock is
//   kCannotVerify, never a pass and never a guessed issue kind.
//
// Issue fields: program, line, motionIndex from the motion; axes = joint values at the event,
// in model address order (mm for linear joints, rad for rotary joints); bodies, roles, distance,
// and for measured contacts and near misses the closest points (contactMachine on the body hit,
// movingPointMachine on the first body; machine frame). Work coordinates are not filled (the
// caller knows the work offset).
//
// Not here (yet): stock removal (V12/V13), feed-rate checks of rotary joints (the meaning of F on
// mixed moves is controller_profile.rotary_feed_g94, M2), TCPC (M3), arcs (the caller cuts them
// into chords and passes the chord bound as extraClearance), the M06 sequence. The NC replay
// (MachineSim) still refuses machines with rotary joints: the interpreter has no rotary words
// yet (V5), and V13 joins this model to the replay.
//
// Determinism: findings and issues in path order (leg, sample, body ids); std::map only.
#pragma once

#include <map>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "engine/ports/collision_world.h"
#include "engine/sim/machine/kinematics.h"
#include "engine/sim/machine/machine_sim.h"
#include "engine/sim/machine/rotary_sweep.h"
#include "engine/sim/setup/hsim_setup.h"
#include "engine/types/frame.h"
#include "engine/types/machine.h"
#include "engine/types/mesh.h"
#include "engine/types/result.h"
#include "engine/types/tool.h"

namespace cam::sim::machine {

struct RotaryModelInput {
  const MachineDefinition* machine = nullptr;
  std::vector<setup::FixtureSpec> fixtures;    // part coordinates
  std::optional<Mesh> stock;                   // part coordinates; must contain the material
  Frame partOnWorkpieceLink;                   // part coordinates -> workpiece link home coordinates
  std::optional<ToolAssembly> tool;            // in the spindle; nullopt: no tool
};

struct RotaryAxisTarget {
  double value = 0.0;          // linear: machine joint value, mm; rotary: program angle, rad
  bool incremental = false;    // rotary only (linear values are already machine positions)
};

struct RotaryMotion {
  bool rapid = true;           // G0; false: feed (G1)
  JointValues from;            // every address of the machine; NaN = unknown
  std::map<std::string, RotaryAxisTarget> targets;   // the axes the block names
  double extraClearance = 0.0; // mm added to both clearances (e.g. a chord bound)
  std::string program;
  int line = 0;
  long long motionIndex = -1;
};

struct RotaryMotionResult {
  bool swept = false;          // the contact check ran over the whole path
  JointValues to;              // resolved end (empty when the targets could not be resolved)
  std::vector<std::vector<JointLeg>> paths;   // every path swept (each a list of legs)
  std::vector<Issue> issues;
};

// Step 3 for any model: the paths (each a list of straight joint-space legs) of a motion from
// `from` to `to` (every address, finite; else kUnsupported), or the reason it cannot be
// verified (kUnsupported with the message). Uses opt.rotaryAxes[address].interpolation and
// opt.rapidPath. RotaryMachineModel::plan and the NC replay (machine_sim.cc) both use it.
Result<std::vector<std::vector<JointLeg>>> planJointPaths(const KinematicModel& kin, const SimOptions& opt,
                                                          const JointValues& from, const JointValues& to, bool rapid);

class RotaryMachineModel {
 public:
  static Result<RotaryMachineModel> create(const RotaryModelInput& input, const CollisionWorldFactory& factory,
                                           const SimOptions& options);

  const KinematicModel& kinematics() const { return *kin_; }
  // Body names in the world (machine bodies, fixtures, "stock", "flutes", "shank", "holder").
  std::vector<std::string> bodyNames() const;

  // Steps 1-4 above. Errors only for port failures; everything else is issues.
  Result<RotaryMotionResult> check(const RotaryMotion& motion);

  // Step 1 for one rotary address: the end joint value, or an error message ("cannot verify").
  Result<double> resolveRotary(const std::string& address, double from, const RotaryAxisTarget& target) const;
  // Step 3: the paths (each a list of legs) for a motion from `from` to `to`, or the reason it
  // cannot be verified (kUnsupported error with the message).
  Result<std::vector<std::vector<JointLeg>>> plan(const JointValues& from, const JointValues& to, bool rapid) const;

 private:
  struct Body {
    std::string name;
    BodyRole role = BodyRole::kMachineBody;
    SweepBody sweep;
  };

  std::unique_ptr<KinematicModel> kin_;
  std::unique_ptr<CollisionWorld> world_;
  std::vector<Body> bodies_;
  std::vector<std::pair<CollisionBodyId, CollisionBodyId>> ignored_;
  SimOptions opt_;
};

}  // namespace cam::sim::machine
