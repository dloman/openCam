// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
//
// Card V13 (RFC 0010 milestone M1): contact checks and stock for the NC replay (machine_sim.h)
// on a machine with rotary joints. Safety-critical: decides that a motion on a rotary machine
// cannot make contact, and keeps the stock the later checks compare against.
//
// MachineSim keeps doing everything that does not depend on the machine's shape (offsets, H,
// G43/G49, events, the XYZ machine path of each motion, travel of X/Y/Z, feed and spindle
// checks) and hands each motion here as straight joint-space legs (JointLeg: every address,
// linear joints in mm, rotary joints in rad). Every motion goes through the posed path below,
// whether or not it turns a rotary axis: a motion with the table tilted is a translation of the
// tool relative to a rotated workpiece link, and nothing here assumes an untilted table.
//
// Scene: two CollisionWorlds, every body placed by the kinematics (KinematicModel, V10 trig).
//   World A ("machine"): machine bodies on their links, the job's fixtures and the stock on the
//     workpiece link (part coordinates through partOnWorkpieceLink), and the tool's flutes,
//     shank and holder (tool_bodies.h solids, NOT eroded) on the spindle link. Never paired:
//     bodies on rigidly connected links (same link included; so the tool never against the
//     spindle link's bodies), the tool parts and the spindle-link bodies against the stock
//     (world B decides those).
//   World B ("stock"): the stock and, on the spindle link, the tool parts ERODED by `erosion`
//     both across and along the tool axis (erodeProfile(radial = erosion, up = erosion)) and
//     the spindle-link machine bodies (not eroded). Only stock pairs.
//   Each motion's legs are checked in both worlds by sweepJointPath (rotary_sweep.h: RFC 0010
//   2.1 bound, 2.2 rule, grown-box level 1): contact clearance extraClearance (arc chord bound),
//   near clearance nearMissClearance - 1e-6 + extraClearance, step min(rotaryStepBound,
//   nearMissClearance), floor min(rotaryStepFloor, step), at most rotaryMaxSamples queries.
//
// Classification (moving body first in Issue::bodies: flutes, shank, holder, spindle body,
// machine body, fixture, stock):
//   anything with a fixture ............................... kFixtureContact
//   stock vs a machine body not on the spindle link ........ kMachineContact
//   any other pair of world A ............................. kMachineContact
//   flutes vs stock on a rapid (G0, G28, G53, M06 move) ... kRapidIntoStock
//   flutes vs stock on a positioning feed ................. kRapidIntoStock ("positioning feed")
//   flutes vs stock on any other feed ..................... cutting: not checked
//   shank / holder / spindle body vs stock ................ kShankContact / kHolderContact /
//                                                           kSpindleContact
//   distance in (contact, near] ........................... kNearMiss (warning); not for the
//                                                           flutes or the shank against the
//                                                           stock (cutting, riding in its cut)
//   bound unresolved at the floor (lower bound <= contact)  kCannotVerify
//   sample limit reached .................................. kCannotVerify
//
// Stock (the dexel stock, engine/stock/dexel, Z grid in PART coordinates: the job's stock box,
// part zero = the setup work offset). The worlds hold a mesh exported from a dexel snapshot
// (stockMesh: each ray's segments extended over its cell), refreshed at each tool change,
// every stockRefreshVolume mm^3 removed (checked every stockCommitMotions motions), and on
// demand below. Removal only takes material away, so a mesh exported earlier holds at least the
// material of every later snapshot: a check against it never misses a contact.
//   - A stock finding on a mesh older than the current snapshot is confirmed: the current
//     snapshot is exported and the world swept again (both worlds' stock pairs).
//   - Own cut (feed moves only, as V4's ownCut): a shank, holder or spindle contact with the
//     stock is checked again piece by piece: piece k is swept against the stock after this
//     motion's own cut of pieces 0..k-1. During piece k the real stock is the stock before the
//     motion minus the material the flutes really removed up to that instant, which contains
//     the removal of pieces 0..k-1 by the rule below; so the stock piece k is checked against
//     holds at least the real material at every instant of piece k, and the re-check never
//     hides a contact. Pieces are at most min(5, half the height of the lowest non-flute tool
//     part above the tip) mm of tip travel (fewer false contacts, not safety).
//   - Removal after each motion (and after each own-cut piece), along `cutLegs`:
//       * a leg that turns no rotary joint is a translation of the tool relative to the
//         workpiece link (the tool axis is fixed in the part frame): one PosedMove from the tip
//         at the start to the tip at the end, tool axis in part coordinates; the dexel removes
//         only material inside the real swept tool (its own conservative rule);
//       * a leg that turns a rotary joint is NOT cut along chords (a straight chord between two
//         poses of a rotating part passes nearer the rotation centre than the real path and
//         would remove material the real tool never reaches). It is cut as the tool standing
//         at sampled poses (zero-length PosedMoves): every removed point lies inside the real
//         tool at one real instant. Between samples material is left (scallops): more
//         material than the real stock, which only adds contacts later (fail-safe). Samples:
//         tip travel in the part frame (32 chords of the leg) / (resolution / 4), at most
//         20000; the scallop is then below 1 um for tools of radius 0.5 mm and more.
//     THE RULE: the dexel stock (and every mesh exported from it) always holds at least the
//     real remaining material at the resolution stated. Under-removal is the only error any
//     cut may make. That is safe for every check made against the stock here, because no check
//     relies on material being gone: a contact is reported where material is present, and
//     material that is really gone but still held only adds contacts ("issues found" or
//     "cannot verify", never "verified" wrongly). The one place where removed material is
//     needed (a feed's own cut ahead of the shank and holder) uses the same inner removal, so
//     it too can only keep more material than the real cut leaves.
//   - The dexel's own checks during removal are an independent second check (rays against the
//     exact tool, not meshes): a rapid whose cutter removes material, and shank / holder
//     material left after the cutter's removal, are kDexelRapidIntoStock / kDexelShankContact /
//     kDexelHolderContact (errors; once per kind and motion). Zero-length samples make this
//     check a sampled one under rotation; the proven check is the sweep above.
//   - Contacts are decided to the dexel resolution: material is known on the rays (cell
//     centres) and the mesh extends it over each cell, so the tool parts used against the mesh
//     are eroded by resolution * sqrt(2) / 2 + stockContactTolerance across AND along the tool
//     axis (with the part tilted, a horizontal offset in the part frame has a component along
//     the tool axis). A contact shallower than that is left to the dexel's own check.
//   - Each exported box (one merged run of equal rays, closed, its own 8 vertices) is grown by
//     1e-4 mm on every side before it goes into a collision world: touching boxes would share
//     vertices, which the collision world welds into an invalid mesh. Growing only adds
//     material (the rule above holds); dexel coordinates differ by at least 1 um, so no gap
//     between boxes closes.
//   - If the dexel stock fails (a cut, an export or a geometry update), stock tracking stops;
//     every later stock finding is kCannotVerify. The last mesh stays in the worlds (it holds
//     more material than the stock, so nothing is missed).
//
// Unknown start (verticallySeparated): a motion from an X/Y/Z position that is not known is
// accepted only when no rotary joint turns, every unknown axis is linear and horizontal, every
// rotary joint is known, and every pair of bodies on links that are not rigidly connected
// (tool parts against the stock included) stays more than nearMissClearance apart in machine Z
// at every given point (unknown axes at 0: horizontal axes do not change heights; a translation
// moves every point along a line, so the end points bound the heights between them).
//
// Determinism: findings in sweep order; std::map and sorted vectors only; poses from
// KinematicModel; the arithmetic of this file is contraction-free (no FMA), so the dexel stock
// and its hash are the same bits natively and in the WebAssembly build.
#pragma once

#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "engine/ports/collision_world.h"
#include "engine/ports/stock_model.h"
#include "engine/sim/machine/kinematics.h"
#include "engine/sim/machine/machine_sim.h"
#include "engine/sim/machine/rotary_sweep.h"
#include "engine/sim/setup/hsim_setup.h"
#include "engine/types/box.h"
#include "engine/types/frame.h"
#include "engine/types/machine.h"
#include "engine/types/result.h"
#include "engine/types/tool.h"

namespace cam::sim::machine {

struct ReplayInput {
  const MachineDefinition* machine = nullptr;
  const KinematicModel* kinematics = nullptr;   // must outlive the replay
  std::vector<setup::FixtureSpec> fixtures;      // part coordinates
  Frame partOnWorkpieceLink;                     // part coordinates -> workpiece link home coordinates
  Box3 stockBox;                                 // part coordinates
  double erosion = 0.0;                          // mm, tool parts against the stock mesh (see above)
  SimOptions options;                            // clearances, stock, rotary sweep, stats
  std::vector<StockSnapshotInfo>* snapshots = nullptr;   // every export is appended (result data)
};

struct ReplayMotion {
  std::vector<JointLeg> legs;      // every leg to check (all paths the control may take)
  std::vector<JointLeg> cutLegs;   // the path the stock is cut along
  bool rapid = false;              // G0, G28, G53, M06 move: flutes in stock are a rapid into stock
  bool positioning = false;        // a feed at the positioning feed: the same, message says so
  double extraClearance = 0.0;     // mm (arc chord bound)
  long long motionIndex = -1;
  Vec3 workZero;                   // part zero of the motion's work offset, workpiece-link home
                                   // coordinates (contact points in work coordinates; NaN: unknown)
};

class RotaryReplay {
 public:
  static Result<std::unique_ptr<RotaryReplay>> create(const ReplayInput& input, const CollisionWorldFactory& factory);

  // The tool now in the spindle (nullptr: none). kInvalidArgument with the reason when its
  // bodies cannot be built (the caller reports it and refuses the tool's motions).
  Status setTool(const ToolAssembly* tool);

  // Checks one motion (both worlds, confirmation, own cut), then cuts it into the stock.
  // Returned issues carry kind, severity, bodies, roles, distance, axes, contact points and the
  // message text after "<program> line <n>: "; the caller adds program, line, motion index and
  // context. Errors: a port or kinematics failure (the caller reports "cannot verify").
  Result<std::vector<Issue>> motion(const ReplayMotion& motion);

  // At M06: export the stock if anything was cut since the last export.
  void toolChange(long long throughMotion);

  // See "Unknown start" above. `points`: every address; NaN only on unknown linear axes.
  bool verticallySeparated(const std::vector<JointValues>& points, std::string& why) const;

  bool stockBroken() const { return broken_; }
  // contentHash (dexel_grid.h) of the current stock; 0 when tracking stopped.
  std::uint64_t stockHash() const;

 private:
  enum class Part { kNone, kFlutes, kShank, kHolder };
  struct Body {
    std::string name;
    BodyRole role = BodyRole::kMachineBody;
    Part part = Part::kNone;
    SweepBody sweep;
  };
  struct World {
    std::unique_ptr<CollisionWorld> cw;
    std::vector<Body> bodies;
    std::vector<std::pair<CollisionBodyId, CollisionBodyId>> ignored;   // also ignored in cw
    std::string label;
  };
  struct Finding {
    int world = 0;                 // 0: A, 1: B
    PairFinding pair;
    const Body* moving = nullptr;
    const Body* other = nullptr;
  };
  struct State;   // dexel stock and snapshot bookkeeping (rotary_replay.cc)

  RotaryReplay();
  Result<std::vector<Finding>> sweepWorld(int world, const std::vector<JointLeg>& legs, double extra, bool flutesVsStock,
                                          bool onlyNonFlute);
  Status refresh(const std::string& reason, long long throughMotion);
  Status cut(const std::vector<JointLeg>& legs, bool rapid, long long motionIndex, std::vector<StockIssue>* issues);
  Result<Frame> linkPose(const JointValues& q, int link) const;
  bool meshStale() const;
  std::string stockLabel() const;

  ReplayInput in_;
  int spindle_ = -1, wp_ = -1;
  World a_, b_;
  bool hasShank_ = false, toolOk_ = false;
  std::optional<ToolAssembly> tool_;
  Frame toolLocal_;
  double pieceLength_ = 5.0;
  bool broken_ = false;
  std::string brokenWhy_;
  bool stockGone_ = false;
  int sinceVolumeCheck_ = 0;
  std::shared_ptr<State> state_;
};

}  // namespace cam::sim::machine
