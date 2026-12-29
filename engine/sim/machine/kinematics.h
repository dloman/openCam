// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
//
// Package V4: forward kinematics for any valid RFC 0007 machine tree (engine/types/machine.h).
//
// Conventions (from machine.h): every joint axis, rotary origin, body placement, and the spindle
// are given in the machine frame at the home pose (all joints 0). A link's pose is the product
// of exponentials of its ancestors' joints, root first, each taken in the home machine frame:
//
//   pose(link) = M(j_1, q_1) * M(j_2, q_2) * ... * M(j_k, q_k)
//
// where j_1 is the joint of the first link below "base" on the path to `link` and j_k is the
// link's own joint. M(linear, q) translates by axis * q (mm); M(rotary, q) turns by q (rad,
// right-hand rule about axis) about the line through origin. A point p given in home machine
// coordinates on the link is at pose(link).toParent(p) in the machine frame at joint values q.
//
// Contract
//   - KinematicModel::create() runs validate() (RFC 0007) and fails with its error.
//   - linkPoses() needs a value for every addressed joint and nothing else (kInvalidArgument
//     otherwise); non-finite values, and rotary values outside the trig domain
//     (|q| > kDetTrigMaxArg, about 1.6e6 rad), are kInvalidArgument. Joint limits are NOT
//     checked here.
//   - Rotations use the deterministic trig of det_trig.h (card V10, RFC 0010 section 7) and
//     contraction-free arithmetic, so rotary poses are the same bits natively and in the wasm
//     build; multiples of 90 deg are exact. Linear joints are exact translations.
//   - Exact to floating point; deterministic; no allocation of unordered containers.
#pragma once

#include <map>
#include <string>
#include <vector>

#include "engine/types/frame.h"
#include "engine/types/machine.h"
#include "engine/types/result.h"
#include "engine/types/vec.h"

namespace cam::sim::machine {

// Joint values by program address ("X", "Y", "Z", "A", ...): mm for linear, rad for rotary.
using JointValues = std::map<std::string, double>;

// Frame algebra. compose(a, b) maps b's local coordinates through b, then a:
// compose(a, b).toParent(p) == a.toParent(b.toParent(p)).
Frame compose(const Frame& a, const Frame& b);
Frame inverse(const Frame& f);
// Rotation by `angle` (rad, right-hand rule) about the line through `point` along unit `axis`.
Frame rotationAbout(Vec3 axis, Vec3 point, double angle);
// Motion of one joint at value q in the home frame (identity for fixed joints).
Frame jointMotion(const Joint& joint, double q);

class KinematicModel {
 public:
  static Result<KinematicModel> create(const MachineDefinition& machine);

  std::size_t linkCount() const { return links_.size(); }
  const Link& link(std::size_t index) const { return links_[index]; }
  // Index in definition order, or -1.
  int linkIndex(const std::string& name) const;
  // Addresses of the non-fixed joints, in link definition order.
  const std::vector<std::string>& addresses() const { return addresses_; }
  // Link that the address drives, or -1.
  int linkOfAddress(const std::string& address) const;
  // True when every non-fixed joint is linear (every link only translates).
  bool pureTranslation() const;
  // True when no non-fixed joint lies on the tree path between the two links.
  bool rigidlyConnected(int a, int b) const;

  // Pose of every link (index = definition order) at joint values q.
  Result<std::vector<Frame>> linkPoses(const JointValues& q) const;
  Result<Frame> linkPose(const std::string& link, const JointValues& q) const;

 private:
  std::vector<Link> links_;
  std::vector<int> parent_;          // -1 for base
  std::vector<int> topo_;            // parents before children, ties in definition order
  std::vector<std::string> addresses_;
  std::vector<int> addressLink_;     // parallel to addresses_
};

}  // namespace cam::sim::machine
