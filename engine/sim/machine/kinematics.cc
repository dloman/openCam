// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
#include "engine/sim/machine/kinematics.h"

#include <cmath>

#include "engine/sim/machine/det_trig.h"

namespace cam::sim::machine {
namespace {

// Rotation arithmetic with one IEEE operation per statement, so no compiler fuses a multiply
// and an add into an FMA (clang contracts inside one expression by default, e.g. in vec.h's dot
// and cross). Rotary poses are then the same bits natively and in the wasm build (RFC 0010
// section 7). Translations need no care: Frame's operators do one operation per element.
double dot3(Vec3 a, Vec3 b) {
  double r = a.x * b.x;
  double t = a.y * b.y;
  r = r + t;
  t = a.z * b.z;
  return r + t;
}

double diff2(double a, double b, double c, double d) {   // a * b - c * d
  const double l = a * b;
  const double r = c * d;
  return l - r;
}

Vec3 cross3(Vec3 a, Vec3 b) {
  return {diff2(a.y, b.z, a.z, b.y), diff2(a.z, b.x, a.x, b.z), diff2(a.x, b.y, a.y, b.x)};
}

Vec3 scale3(Vec3 a, double s) { return {a.x * s, a.y * s, a.z * s}; }
Vec3 add3(Vec3 a, Vec3 b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }

}  // namespace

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
  // Deterministic trig (det_trig.h): identical bits on every platform; exact at multiples of
  // 90 deg (so a B90 pose is an exact axis permutation for an axis-aligned joint).
  const double n = std::sqrt(dot3(axis, axis));
  const Vec3 u{axis.x / n, axis.y / n, axis.z / n};
  const SinCos sc = detSinCos(angle);
  const double c = sc.cos, s = sc.sin, t = 1.0 - c;
  // Rodrigues: R v = v c + (u x v) s + u (u . v) t, applied to the basis vectors.
  auto rot = [&](Vec3 v) {
    const double ut = dot3(u, v) * t;
    return add3(add3(scale3(v, c), scale3(cross3(u, v), s)), scale3(u, ut));
  };
  Frame f;
  f.x = rot({1, 0, 0});
  f.y = rot({0, 1, 0});
  f.z = rot({0, 0, 1});
  const Vec3 rp = rot(point);
  f.origin = {point.x - rp.x, point.y - rp.y, point.z - rp.z};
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
    const Link& l = links_[static_cast<std::size_t>(linkOfAddress(address))];
    if (l.joint.type == JointType::kRotary && !(std::fabs(value) <= kDetTrigMaxArg))
      return makeError(ErrorCode::kInvalidArgument, "kinematics: rotary value for '" + address +
                                                        "' is outside the trig domain (|q| <= 1.6e6 rad)");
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
