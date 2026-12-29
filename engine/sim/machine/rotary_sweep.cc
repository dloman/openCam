// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
//
// Rotary sweep with the RFC 0010 2.1 bound and the 2.2 sampling rule (rotary_sweep.h holds the
// argument; the comments here point to its steps).
#include "engine/sim/machine/rotary_sweep.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <map>
#include <optional>
#include <set>

#include "engine/types/box.h"

namespace cam::sim::machine {
namespace {

// Port distance accuracy (collision_world.h: exact to 1e-6 mm).
constexpr double kDistTol = 1e-6;
// Level 1 margin: the world's enlargement of revolved solids and rounding (as machine_sim.cc).
constexpr double kLevel1Margin = 0.1;
// rho rounding allowance.
constexpr double kRhoRel = 1e-9, kRhoAbs = 1e-9;

using PairKey = std::pair<CollisionBodyId, CollisionBodyId>;

PairKey key(CollisionBodyId a, CollisionBodyId b) { return a < b ? PairKey{a, b} : PairKey{b, a}; }

double lineDistance(Vec3 p, Vec3 origin, Vec3 unitAxis) {
  const Vec3 d = p - origin;
  const Vec3 perp = d - unitAxis * dot(d, unitAxis);
  return norm(perp);
}

Box3 postBox(const Box3& b, const Frame& f) {
  Box3 out;
  for (int k = 0; k < 8; ++k)
    out.expand(f.toParent({k & 1 ? b.max.x : b.min.x, k & 2 ? b.max.y : b.min.y, k & 4 ? b.max.z : b.min.z}));
  return out;
}

bool separated(const Box3& a, double ga, const Box3& b, double gb, double t) {
  const double g = ga + gb + t;
  return a.min.x > b.max.x + g || b.min.x > a.max.x + g || a.min.y > b.max.y + g || b.min.y > a.max.y + g ||
         a.min.z > b.max.z + g || b.min.z > a.max.z + g;
}

// Root-first list of the moving links on the path from the root to `link` (inclusive).
std::vector<int> movingChain(const KinematicModel& m, int link) {
  std::vector<int> chain;
  for (int i = link; i >= 0;) {
    const Link& l = m.link(static_cast<std::size_t>(i));
    if (l.joint.type != JointType::kFixed) chain.push_back(i);
    i = l.parent.empty() ? -1 : m.linkIndex(l.parent);
  }
  std::reverse(chain.begin(), chain.end());
  return chain;
}

int addressIndex(const KinematicModel& m, const std::string& address) {
  const auto& a = m.addresses();
  for (std::size_t i = 0; i < a.size(); ++i)
    if (a[i] == address) return static_cast<int>(i);
  return -1;
}

}  // namespace

Result<std::vector<double>> displacementCoefficients(const KinematicModel& model, const SweepBody& body,
                                                     const JointValues& lo, const JointValues& hi) {
  if (body.link < 0 || static_cast<std::size_t>(body.link) >= model.linkCount())
    return makeError(ErrorCode::kInvalidArgument, "rotary sweep: body has no link");
  if (body.localBox.empty()) return makeError(ErrorCode::kInvalidArgument, "rotary sweep: body has an empty box");
  std::vector<double> rho(model.addresses().size(), 0.0);
  const std::vector<int> chain = movingChain(model, body.link);
  auto range = [&](const Link& l, double& a, double& b) -> bool {
    auto ia = lo.find(l.address), ib = hi.find(l.address);
    if (ia == lo.end() || ib == hi.end() || !(ia->second <= ib->second) || !std::isfinite(ia->second) ||
        !std::isfinite(ib->second))
      return false;
    a = ia->second;
    b = ib->second;
    return true;
  };
  // Body ball in its link's home coordinates.
  const Vec3 c0 = body.local.toParent((body.localBox.min + body.localBox.max) * 0.5);
  const double r0 = norm(body.localBox.max - body.localBox.min) * 0.5;
  for (std::size_t p = 0; p < chain.size(); ++p) {
    const Link& li = model.link(static_cast<std::size_t>(chain[p]));
    const int ai = addressIndex(model, li.address);
    if (ai < 0) return makeError(ErrorCode::kInternal, "rotary sweep: joint without address");
    if (li.joint.type == JointType::kLinear) {
      rho[static_cast<std::size_t>(ai)] = norm(li.joint.axis) * (1.0 + kRhoRel);
      continue;
    }
    // Ball after the downstream joints p+1..k, innermost (k) first.
    Vec3 c = c0;
    double r = r0;
    for (std::size_t j = chain.size(); j-- > p + 1;) {
      const Link& lj = model.link(static_cast<std::size_t>(chain[j]));
      double a = 0, b = 0;
      if (!range(lj, a, b))
        return makeError(ErrorCode::kInvalidArgument, "rotary sweep: no joint range for '" + lj.address + "'");
      if (lj.joint.type == JointType::kLinear) {
        c = c + lj.joint.axis * ((a + b) * 0.5);
        r = r + norm(lj.joint.axis) * ((b - a) * 0.5);
      } else {
        const Vec3 u = normalized(lj.joint.axis);
        const double dc = lineDistance(c, lj.joint.origin, u);
        // Option A: ball about the foot of c on the axis.
        const Vec3 foot = lj.joint.origin + u * dot(c - lj.joint.origin, u);
        const double rA = dc + r;
        // Option B: c turned to mid-range; every image within the arc dc * half range.
        const double rB = r + dc * ((b - a) * 0.5);
        if (rB < rA) {
          c = rotationAbout(lj.joint.axis, lj.joint.origin, (a + b) * 0.5).toParent(c);
          r = rB;
        } else {
          c = foot;
          r = rA;
        }
      }
    }
    const double d = lineDistance(c, li.joint.origin, normalized(li.joint.axis)) + r;
    rho[static_cast<std::size_t>(ai)] = d * (1.0 + kRhoRel) + kRhoAbs;
  }
  for (double v : rho)
    if (!std::isfinite(v)) return makeError(ErrorCode::kInvalidArgument, "rotary sweep: displacement bound not finite");
  return rho;
}

namespace {

struct Seen {
  double distance;
  Vec3 pa, pb;   // points on key.first, key.second
};

struct Sample {
  double t = 0.0;
  JointValues q;
  std::map<PairKey, Seen> pairs;
};

class LegSweeper {
 public:
  LegSweeper(const KinematicModel& model, CollisionWorld& world, const std::vector<SweepBody>& bodies,
             const std::set<PairKey>& ignored, const SweepOptions& opt, SweepResult& out)
      : model_(model), world_(world), bodies_(bodies), ignored_(ignored), opt_(opt), out_(out) {}

  // Returns false on a port / kinematics error (error_ set) or when exhausted.
  bool run(std::size_t legIndex, const JointLeg& leg) {
    leg_ = legIndex;
    from_ = leg.from;
    to_ = leg.to;
    const auto& addrs = model_.addresses();
    JointValues lo, hi;
    for (const auto& a : addrs) {
      auto f = from_.find(a), t = to_.find(a);
      if (f == from_.end() || t == to_.end() || !std::isfinite(f->second) || !std::isfinite(t->second)) {
        error_ = "rotary sweep: leg " + std::to_string(legIndex) + " has no finite value for '" + a + "'";
        return false;
      }
      lo[a] = std::min(f->second, t->second);
      hi[a] = std::max(f->second, t->second);
    }
    // 2.1: delta_b over the whole leg.
    deltaLeg_.assign(bodies_.size(), 0.0);
    for (std::size_t b = 0; b < bodies_.size(); ++b) {
      auto rho = displacementCoefficients(model_, bodies_[b], lo, hi);
      if (!rho.ok()) {
        error_ = rho.error().message;
        return false;
      }
      double d = 0.0;
      for (std::size_t i = 0; i < addrs.size(); ++i) d += rho.value()[i] * (hi[addrs[i]] - lo[addrs[i]]);
      deltaLeg_[b] = d;
    }
    // Reportable pairs and the largest pair delta over the leg.
    pairs_.clear();
    double maxPair = 0.0;
    for (std::size_t a = 0; a < bodies_.size(); ++a)
      for (std::size_t b = a + 1; b < bodies_.size(); ++b) {
        if (!reportable(a, b)) continue;
        pairs_.push_back({a, b});
        maxPair = std::max(maxPair, deltaLeg_[a] + deltaLeg_[b]);
      }
    if (pairs_.empty()) return true;
    if (!std::isfinite(maxPair)) {
      error_ = "rotary sweep: displacement bound not finite";
      return false;
    }
    const double steps = std::ceil(maxPair / opt_.stepBound);
    if (!(steps <= static_cast<double>(opt_.maxSamples))) {
      out_.exhausted = true;
      return false;
    }
    n_ = std::max<long long>(1, static_cast<long long>(steps));
    clearance_ = opt_.nearClearance + (maxPair / static_cast<double>(n_)) * 0.5 + 2.0 * kDistTol;
    out_.stats.steps += n_;
    samples_.clear();
    for (long long k = 0; k < n_; ++k) {
      const double ta = param(k), tb = param(k + 1);
      if (opt_.levelOne) {
        bool far = false;
        if (!levelOneFar(ta, far)) return false;
        if (far) {
          ++out_.stats.level1Skipped;
          continue;
        }
      }
      const Sample* sa = sample(ta);
      if (!sa) return false;
      const Sample* sb = sample(tb);
      if (!sb) return false;
      // Pairs reported at either end, in key order.
      std::set<PairKey> seen;
      for (const auto& [k2, v] : sa->pairs) seen.insert(k2);
      for (const auto& [k2, v] : sb->pairs) seen.insert(k2);
      for (const PairKey& pk : seen) {
        if (hasContact(pk)) continue;
        const double dp = pairDelta(pk) / static_cast<double>(n_);
        if (!resolve(pk, ta, tb, dp)) return false;
      }
      // Keep memory bounded: samples before ta are no longer needed.
      while (!samples_.empty() && samples_.begin()->first < ta) samples_.erase(samples_.begin());
    }
    return true;
  }

  const std::string& error() const { return error_; }
  const std::map<PairKey, PairFinding>& findings() const { return best_; }

 private:
  struct PairIdx {
    std::size_t a, b;
  };

  bool reportable(std::size_t a, std::size_t b) const {
    const SweepBody& x = bodies_[a];
    const SweepBody& y = bodies_[b];
    if (x.group != 0 && x.group == y.group) return false;
    return !ignored_.contains(key(x.id, y.id));
  }

  double param(long long k) const { return k == n_ ? 1.0 : static_cast<double>(k) / static_cast<double>(n_); }

  JointValues jointsAt(double t) const {
    JointValues q;
    for (const auto& [a, f] : from_) {
      const double e = to_.at(a);
      q[a] = t == 1.0 ? e : t == 0.0 ? f : f + (e - f) * t;
    }
    return q;
  }

  std::size_t bodyIndex(CollisionBodyId id) const {
    for (std::size_t i = 0; i < bodies_.size(); ++i)
      if (bodies_[i].id == id) return i;
    return bodies_.size();
  }

  double pairDelta(const PairKey& pk) const {
    const std::size_t a = bodyIndex(pk.first), b = bodyIndex(pk.second);
    if (a >= bodies_.size() || b >= bodies_.size()) return std::numeric_limits<double>::infinity();
    return deltaLeg_[a] + deltaLeg_[b];
  }

  bool posesAt(const JointValues& q, std::vector<Frame>& out) {
    auto p = model_.linkPoses(q);
    if (!p.ok()) {
      error_ = p.error().message;
      return false;
    }
    out.resize(bodies_.size());
    for (std::size_t b = 0; b < bodies_.size(); ++b)
      out[b] = compose(p.value()[static_cast<std::size_t>(bodies_[b].link)], bodies_[b].local);
    return true;
  }

  // Level 1 (rotary_sweep.h): every reportable pair's grown boxes separated on the step.
  bool levelOneFar(double ta, bool& far) {
    far = false;
    std::vector<Frame> poses;
    if (!posesAt(jointsAt(ta), poses)) return false;
    std::vector<Box3> boxes(bodies_.size());
    for (std::size_t b = 0; b < bodies_.size(); ++b) boxes[b] = postBox(bodies_[b].localBox, poses[b]);
    const double t = opt_.nearClearance + kLevel1Margin;
    for (const auto& p : pairs_) {
      const double ga = deltaLeg_[p.a] / static_cast<double>(n_), gb = deltaLeg_[p.b] / static_cast<double>(n_);
      if (boxes[p.a].empty() || boxes[p.b].empty() || !std::isfinite(ga + gb)) return true;
      if (!separated(boxes[p.a], ga, boxes[p.b], gb, t)) return true;
    }
    far = true;
    return true;
  }

  // Queried sample at t (cached). nullptr on error / exhaustion.
  const Sample* sample(double t) {
    auto it = samples_.find(t);
    if (it != samples_.end()) return &it->second;
    if (out_.stats.samples >= opt_.maxSamples) {
      out_.exhausted = true;
      return nullptr;
    }
    Sample s;
    s.t = t;
    s.q = jointsAt(t);
    std::vector<Frame> poses;
    if (!posesAt(s.q, poses)) return nullptr;
    for (std::size_t b = 0; b < bodies_.size(); ++b)
      if (auto st = world_.setPose(bodies_[b].id, poses[b]); !st.ok()) {
        error_ = "rotary sweep: " + st.error().message;
        return nullptr;
      }
    ++out_.stats.samples;
    auto r = world_.query(clearance_);
    if (!r.ok()) {
      error_ = "rotary sweep: " + r.error().message;
      return nullptr;
    }
    for (const auto& p : r.value()) {
      const PairKey pk = key(p.first, p.second);
      const std::size_t a = bodyIndex(pk.first), b = bodyIndex(pk.second);
      if (a >= bodies_.size() || b >= bodies_.size()) continue;   // a body this sweep does not move
      if (!reportable(a, b)) continue;
      const bool swap = !(p.first == pk.first);
      s.pairs[pk] = Seen{p.distance, swap ? p.pointOnSecond : p.pointOnFirst, swap ? p.pointOnFirst : p.pointOnSecond};
    }
    return &samples_.emplace(t, std::move(s)).first->second;
  }

  bool hasContact(const PairKey& pk) const {
    auto it = best_.find(pk);
    return it != best_.end() && it->second.outcome == SweepOutcome::kContact;
  }
  bool hasNear(const PairKey& pk) const { return best_.contains(pk); }

  void record(const PairKey& pk, SweepOutcome o, double distance, bool measured, const Sample& s, const Seen* seen) {
    auto it = best_.find(pk);
    if (it != best_.end() && static_cast<int>(it->second.outcome) >= static_cast<int>(o)) return;
    PairFinding f;
    f.outcome = o;
    f.first = pk.first;
    f.second = pk.second;
    f.distance = distance;
    f.measured = measured;
    f.leg = leg_;
    f.t = s.t;
    f.at = s.q;
    if (seen) {
      f.pointFirst = seen->pa;
      f.pointSecond = seen->pb;
    }
    best_[pk] = f;
  }

  // Lower bound of the pair's true distance at sample s; records a sample contact / near miss.
  // Returns true when the sample itself is a contact.
  bool atSample(const PairKey& pk, const Sample& s, double& lower) {
    auto it = s.pairs.find(pk);
    if (it == s.pairs.end()) {
      lower = clearance_;   // unreported: distance > clearance (port contract)
      return false;
    }
    const double d = it->second.distance;
    lower = d - kDistTol;
    if (d <= opt_.contactClearance) {
      record(pk, SweepOutcome::kContact, d, true, s, &it->second);
      return true;
    }
    if (d <= opt_.nearClearance) record(pk, SweepOutcome::kNearMiss, d, true, s, &it->second);
    return false;
  }

  // 2.2 on [ta, tb] for one pair with pair delta dp over the interval. False on error.
  bool resolve(const PairKey& pk, double ta, double tb, double dp) {
    const Sample* sa = sample(ta);
    if (!sa) return false;
    double la = 0, lb = 0;
    if (atSample(pk, *sa, la)) return true;
    const Sample* sb = sample(tb);
    if (!sb) return false;
    if (atSample(pk, *sb, lb)) return true;
    const double lower = (la + lb - dp) * 0.5;
    if (lower > opt_.nearClearance) return true;                       // clear, not even near
    if (lower > opt_.contactClearance && hasNear(pk)) return true;     // contact excluded, near known
    if (dp < opt_.floor || !(tb - ta > 0.0) || !((ta + tb) * 0.5 > ta) || !((ta + tb) * 0.5 < tb)) {
      // Floor: unresolved.
      if (lower > opt_.contactClearance)
        record(pk, SweepOutcome::kNearMiss, lower, false, *sa, nullptr);
      else
        record(pk, SweepOutcome::kCannotVerify, lower, false, *sa, nullptr);
      return true;
    }
    ++out_.stats.refinements;
    const double tm = (ta + tb) * 0.5;
    if (!resolve(pk, ta, tm, dp * 0.5)) return false;
    if (hasContact(pk)) return true;
    return resolve(pk, tm, tb, dp * 0.5);
  }

  const KinematicModel& model_;
  CollisionWorld& world_;
  const std::vector<SweepBody>& bodies_;
  const std::set<PairKey>& ignored_;
  const SweepOptions& opt_;
  SweepResult& out_;
  std::string error_;
  std::size_t leg_ = 0;
  JointValues from_, to_;
  std::vector<double> deltaLeg_;
  std::vector<PairIdx> pairs_;
  long long n_ = 1;
  double clearance_ = 0.0;
  std::map<double, Sample> samples_;
  std::map<PairKey, PairFinding> best_;
};

}  // namespace

Result<SweepResult> sweepJointPath(const KinematicModel& model, CollisionWorld& world,
                                   const std::vector<SweepBody>& bodies,
                                   const std::vector<std::pair<CollisionBodyId, CollisionBodyId>>& ignored,
                                   const std::vector<JointLeg>& legs, const SweepOptions& options) {
  if (!(options.contactClearance >= 0.0) || !(options.nearClearance >= options.contactClearance) ||
      !std::isfinite(options.nearClearance) || !(options.stepBound > 0.0) || !std::isfinite(options.stepBound) ||
      !(options.floor > 0.0) || !(options.floor <= options.stepBound) || options.maxSamples < 2)
    return makeError(ErrorCode::kInvalidArgument, "rotary sweep: invalid options");
  std::set<PairKey> ign;
  for (const auto& [a, b] : ignored) ign.insert(key(a, b));
  SweepResult out;
  std::map<PairKey, PairFinding> best;
  for (std::size_t i = 0; i < legs.size(); ++i) {
    LegSweeper s(model, world, bodies, ign, options, out);
    const bool ok = s.run(i, legs[i]);
    for (const auto& [pk, f] : s.findings()) {
      auto it = best.find(pk);
      if (it == best.end() || static_cast<int>(it->second.outcome) < static_cast<int>(f.outcome)) best[pk] = f;
    }
    if (!ok) {
      if (out.exhausted) break;
      return makeError(ErrorCode::kInvalidArgument, s.error());
    }
  }
  for (const auto& [pk, f] : best) out.findings.push_back(f);
  std::sort(out.findings.begin(), out.findings.end(), [](const PairFinding& a, const PairFinding& b) {
    if (a.leg != b.leg) return a.leg < b.leg;
    if (a.t != b.t) return a.t < b.t;
    if (a.first != b.first) return a.first < b.first;
    return a.second < b.second;
  });
  return out;
}

}  // namespace cam::sim::machine
