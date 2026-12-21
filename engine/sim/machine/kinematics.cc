// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
#include "engine/sim/machine/kinematics.h"

#include <cmath>

namespace cam::sim::machine {

Frame compose(const Frame& a, const Frame& b) {
  Frame r;
  r.origin = a.toParent(b.origin);
  r.x = a.directionToParent(b.x);
  r.y = a.directionToParent(b.y);
  r.z = a.directionToParent(b.z);
  return r;
}

Frame inverse(const Frame& f) {
  // Rotation part R has columns x, y, z; the inverse has rows x, y, z.
  Frame r;
  r.x = {f.x.x, f.y.x, f.z.x};
  r.y = {f.x.y, f.y.y, f.z.y};
  r.z = {f.x.z, f.y.z, f.z.z};
  r.origin = -(r.x * f.origin.x + r.y * f.origin.y + r.z * f.origin.z);
  return r;
}

Frame rotationAbout(Vec3 axis, Vec3 point, double angle) {
  const Vec3 u = normalized(axis);
  const double c = std::cos(angle), s = std::sin(angle), t = 1.0 - c;
  // Rodrigues: R v = v c + (u x v) s + u (u . v) t, applied to the basis vectors.
  auto rot = [&](Vec3 v) { return v * c + cross(u, v) * s + u * (dot(u, v) * t); };
  Frame f;
  f.x = rot({1, 0, 0});
  f.y = rot({0, 1, 0});
  f.z = rot({0, 0, 1});
  f.origin = point - rot(point);
  return f;
}

Frame jointMotion(const Joint& joint, double q) {
  switch (joint.type) {
    case JointType::kFixed: return Frame::identity();
    case JointType::kLinear: return Frame::translation(joint.axis * q);
    case JointType::kRotary: return rotationAbout(joint.axis, joint.origin, q);
  }
  return Frame::identity();
}

Result<KinematicModel> KinematicModel::create(const MachineDefinition& machine) {
  if (machine.links.empty()) return makeError(ErrorCode::kInvalidArgument, "kinematics: machine has no links");
  if (auto st = validate(machine); !st.ok()) return st.error();
  KinematicModel k;
  k.links_ = machine.links;
  const std::size_t n = k.links_.size();
  k.parent_.assign(n, -1);
  for (std::size_t i = 0; i < n; ++i) {
    if (k.links_[i].parent.empty()) continue;
    k.parent_[i] = k.linkIndex(k.links_[i].parent);
  }
  // Topological order: repeatedly take links whose parent is placed (validate() rules out cycles).
  std::vector<bool> placed(n, false);
  while (k.topo_.size() < n) {
    bool progress = false;
    for (std::size_t i = 0; i < n; ++i) {
      if (placed[i]) continue;
      if (k.parent_[i] >= 0 && !placed[static_cast<std::size_t>(k.parent_[i])]) continue;
      placed[i] = true;
      k.topo_.push_back(static_cast<int>(i));
      progress = true;
    }
    if (!progress) return makeError(ErrorCode::kInternal, "kinematics: link tree has a cycle");
  }
  for (std::size_t i = 0; i < n; ++i) {
    if (k.links_[i].joint.type == JointType::kFixed) continue;
    if (k.links_[i].address.empty())
      return makeError(ErrorCode::kInvalidArgument, "kinematics: moving joint of link '" + k.links_[i].name +
                                                        "' has no program address");
    k.addresses_.push_back(k.links_[i].address);
    k.addressLink_.push_back(static_cast<int>(i));
  }
  return k;
}

int KinematicModel::linkIndex(const std::string& name) const {
  for (std::size_t i = 0; i < links_.size(); ++i)
    if (links_[i].name == name) return static_cast<int>(i);
  return -1;
}

int KinematicModel::linkOfAddress(const std::string& address) const {
  for (std::size_t i = 0; i < addresses_.size(); ++i)
    if (addresses_[i] == address) return addressLink_[i];
  return -1;
}

bool KinematicModel::pureTranslation() const {
  for (const auto& l : links_)
    if (l.joint.type == JointType::kRotary) return false;
  return true;
}

bool KinematicModel::rigidlyConnected(int a, int b) const {
  // Ancestor chains; the path is a->LCA and b->LCA.
  auto chain = [this](int x) {
    std::vector<int> c;
    for (int i = x; i >= 0; i = parent_[static_cast<std::size_t>(i)]) c.push_back(i);
    return c;
  };
  const std::vector<int> ca = chain(a), cb = chain(b);
  int lca = -1;
  for (int x : ca) {
    for (int y : cb)
      if (x == y) { lca = x; break; }
    if (lca >= 0) break;
  }
  auto moving = [&](const std::vector<int>& c) {
    for (int x : c) {
      if (x == lca) break;
      if (links_[static_cast<std::size_t>(x)].joint.type != JointType::kFixed) return true;
    }
    return false;
  };
  return !moving(ca) && !moving(cb);
}

Result<std::vector<Frame>> KinematicModel::linkPoses(const JointValues& q) const {
  for (const auto& [address, value] : q) {
    if (linkOfAddress(address) < 0)
      return makeError(ErrorCode::kInvalidArgument, "kinematics: no joint with address '" + address + "'");
    if (!std::isfinite(value))
      return makeError(ErrorCode::kInvalidArgument, "kinematics: value for '" + address + "' is not finite");
  }
  std::vector<Frame> poses(links_.size());
  for (int i : topo_) {
    const Link& l = links_[static_cast<std::size_t>(i)];
    double value = 0.0;
    if (l.joint.type != JointType::kFixed) {
      auto it = q.find(l.address);
      if (it == q.end()) return makeError(ErrorCode::kInvalidArgument, "kinematics: no value for address '" + l.address + "'");
      value = it->second;
    }
    const Frame own = jointMotion(l.joint, value);
    const int p = parent_[static_cast<std::size_t>(i)];
    poses[static_cast<std::size_t>(i)] = p < 0 ? own : compose(poses[static_cast<std::size_t>(p)], own);
  }
  return poses;
}

Result<Frame> KinematicModel::linkPose(const std::string& link, const JointValues& q) const {
  const int i = linkIndex(link);
  if (i < 0) return makeError(ErrorCode::kNotFound, "kinematics: no link '" + link + "'");
  auto poses = linkPoses(q);
  if (!poses.ok()) return poses.error();
  return poses.value()[static_cast<std::size_t>(i)];
}

}  // namespace cam::sim::machine
