// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
//
// Rotary machine model (rotary_motion.h, card V11).
#include "engine/sim/machine/rotary_motion.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <limits>
#include <set>

#include "engine/sim/machine/tool_bodies.h"
#include "engine/types/box.h"

namespace cam::sim::machine {
namespace {

constexpr double kLimitTol = 1e-9;          // travel, mm or rad (as machine_sim.cc)
constexpr double kTwoPi = 6.283185307179586;
constexpr double kHalfTurnTie = 1e-9;       // rad: a shortest-path move this close to 180 deg is ambiguous
constexpr double kRadToDeg = 57.29577951308232;

std::string fmt(double v) {
  char buf[48];
  std::snprintf(buf, sizeof buf, "%.4f", v);
  std::string s(buf);
  while (!s.empty() && s.back() == '0') s.pop_back();
  if (!s.empty() && s.back() == '.') s.pop_back();
  return s == "-0" ? "0" : s;
}

std::string where(const std::string& program, int line) {
  return (program.empty() ? std::string() : program + " ") + "line " + std::to_string(line);
}

Box3 profileBox(const std::vector<Vec2>& p) {
  Box3 b;
  for (const auto& q : p) {
    b.expand({-q.x, -q.x, q.y});
    b.expand({q.x, q.x, q.y});
  }
  return b;
}

int rolePriority(BodyRole r) {
  switch (r) {
    case BodyRole::kFlutes: return 0;
    case BodyRole::kShank: return 1;
    case BodyRole::kHolder: return 2;
    case BodyRole::kSpindleBody: return 3;
    case BodyRole::kMachineBody: return 4;
    case BodyRole::kFixture: return 5;
    case BodyRole::kStock: return 6;
  }
  return 7;
}

const char* wrapName(RotaryWrap w) {
  switch (w) {
    case RotaryWrap::kUnset: return "unset";
    case RotaryWrap::kNotContinuous: return "not_continuous";
    case RotaryWrap::kShortestPath: return "shortest_path";
    case RotaryWrap::kSignedDirection: return "signed_direction";
    case RotaryWrap::kUnwound: return "unwound";
  }
  return "?";
}

}  // namespace

Result<RotaryMachineModel> RotaryMachineModel::create(const RotaryModelInput& input, const CollisionWorldFactory& factory,
                                                      const SimOptions& options) {
  if (!input.machine) return makeError(ErrorCode::kInvalidArgument, "rotary model: no machine");
  const MachineDefinition& m = *input.machine;
  auto k = KinematicModel::create(m);
  if (!k.ok()) return k.error();
  RotaryMachineModel r;
  r.opt_ = options;
  r.kin_ = std::make_unique<KinematicModel>(std::move(k).value());
  const KinematicModel& kin = *r.kin_;
  const int spindle = kin.linkIndex(m.spindle.link), wp = kin.linkIndex(m.workpieceLink);
  if (spindle < 0) return makeError(ErrorCode::kInvalidArgument, "rotary model: no spindle link '" + m.spindle.link + "'");
  if (wp < 0) return makeError(ErrorCode::kInvalidArgument, "rotary model: no workpiece link '" + m.workpieceLink + "'");
  if (!factory) return makeError(ErrorCode::kInvalidArgument, "rotary model: no collision world factory");
  r.world_ = factory();
  if (!r.world_) return makeError(ErrorCode::kInvalidArgument, "rotary model: the collision world factory returned nothing");

  auto add = [&](const std::string& name, BodyRole role, int link, const CollisionGeometry& g, const Frame& local,
                 const Box3& box) -> Status {
    for (const auto& b : r.bodies_)
      if (b.name == name) return makeError(ErrorCode::kInvalidArgument, "rotary model: two bodies named '" + name + "'");
    auto id = r.world_->addBody(name, g, link + 1);
    if (!id.ok()) return makeError(id.error().code, "rotary model: body '" + name + "': " + id.error().message);
    Body b;
    b.name = name;
    b.role = role;
    b.sweep.id = id.value();
    b.sweep.link = link;
    b.sweep.local = local;
    b.sweep.localBox = box;
    b.sweep.group = link + 1;
    r.bodies_.push_back(std::move(b));
    return Status::Ok();
  };
  for (const auto& b : m.bodies) {
    if (b.mesh.indices.empty())
      return makeError(ErrorCode::kInvalidArgument, "rotary model: machine body '" + b.name + "' has no mesh");
    const int link = kin.linkIndex(b.link);
    if (link < 0) return makeError(ErrorCode::kInvalidArgument, "rotary model: body '" + b.name + "' has no link");
    CollisionGeometry g;
    g.mesh = b.mesh;
    if (auto st = add(b.name, link == spindle ? BodyRole::kSpindleBody : BodyRole::kMachineBody, link, g, b.placement,
                      bounds(b.mesh));
        !st.ok())
      return st.error();
  }
  for (const auto& f : input.fixtures) {
    auto mesh = setup::tessellate(f.shape);
    if (!mesh.ok()) return makeError(mesh.error().code, "rotary model: fixture '" + f.name + "': " + mesh.error().message);
    CollisionGeometry g;
    g.mesh = mesh.value();
    if (auto st = add(f.name, BodyRole::kFixture, wp, g, input.partOnWorkpieceLink, bounds(g.mesh)); !st.ok())
      return st.error();
  }
  if (input.stock) {
    CollisionGeometry g;
    g.mesh = *input.stock;
    if (auto st = add("stock", BodyRole::kStock, wp, g, input.partOnWorkpieceLink, bounds(g.mesh)); !st.ok())
      return st.error();
  }
  if (input.tool) {
    auto prof = toolProfiles(*input.tool);
    if (!prof.ok()) return makeError(prof.error().code, "rotary model: tool: " + prof.error().message);
    // Tool frame as machine_sim.cc toolLocal: tip at gauge point + direction * gauge length,
    // local +z from the tip toward the spindle.
    const Vec3 dir = normalized(m.spindle.toolDirection);
    Frame tl;
    tl.origin = m.spindle.gaugePoint + dir * input.tool->gaugeLength;
    tl.z = -dir;
    const Vec3 helper = std::fabs(tl.z.z) > 0.9 ? Vec3{0, 1, 0} : Vec3{0, 0, 1};
    tl.x = normalized(cross(helper, tl.z));
    tl.y = cross(tl.z, tl.x);
    auto revolved = [](const std::vector<Vec2>& p) {
      CollisionGeometry g;
      g.kind = CollisionGeometry::Kind::kRevolved;
      g.profile = p;
      return g;
    };
    const ToolProfiles& p = prof.value();
    if (auto st = add("flutes", BodyRole::kFlutes, spindle, revolved(p.flutes), tl, profileBox(p.flutes)); !st.ok())
      return st.error();
    if (p.shank)
      if (auto st = add("shank", BodyRole::kShank, spindle, revolved(*p.shank), tl, profileBox(*p.shank)); !st.ok())
        return st.error();
    if (auto st = add("holder", BodyRole::kHolder, spindle, revolved(p.holder), tl, profileBox(p.holder)); !st.ok())
      return st.error();
  }
  // Bodies on rigidly connected links (other than the same link, which the group filters) are
  // never a pair.
  for (std::size_t i = 0; i < r.bodies_.size(); ++i)
    for (std::size_t j = i + 1; j < r.bodies_.size(); ++j) {
      const int a = r.bodies_[i].sweep.link, b = r.bodies_[j].sweep.link;
      if (a == b || !kin.rigidlyConnected(a, b)) continue;
      if (auto st = r.world_->ignorePair(r.bodies_[i].sweep.id, r.bodies_[j].sweep.id); !st.ok())
        return makeError(st.error().code, "rotary model: " + st.error().message);
      r.ignored_.push_back({r.bodies_[i].sweep.id, r.bodies_[j].sweep.id});
    }
  return r;
}

std::vector<std::string> RotaryMachineModel::bodyNames() const {
  std::vector<std::string> out;
  for (const auto& b : bodies_) out.push_back(b.name);
  return out;
}

Result<double> RotaryMachineModel::resolveRotary(const std::string& address, double from,
                                                 const RotaryAxisTarget& target) const {
  const int li = kin_->linkOfAddress(address);
  if (li < 0) return makeError(ErrorCode::kInvalidArgument, "no axis " + address);
  const Joint& j = kin_->link(static_cast<std::size_t>(li)).joint;
  if (j.type != JointType::kRotary) return makeError(ErrorCode::kInvalidArgument, address + " is not a rotary axis");
  if (!std::isfinite(target.value)) return makeError(ErrorCode::kUnsupported, address + " word is not finite");
  if (target.incremental) return from + target.value;
  RotaryAxisBehaviour b;
  if (auto it = opt_.rotaryAxes.find(address); it != opt_.rotaryAxes.end()) b = it->second;
  if (!j.continuous) {
    if (b.wrap == RotaryWrap::kUnset || b.wrap == RotaryWrap::kNotContinuous) return target.value;
    return makeError(ErrorCode::kUnsupported, std::string("the machine options give wrap ") + wrapName(b.wrap) +
                                                  " for the limited axis " + address + " (contradiction)");
  }
  switch (b.wrap) {
    case RotaryWrap::kUnset:
      return makeError(ErrorCode::kUnsupported, "how an absolute " + address +
                                                    " word moves the continuous axis is not known (rotary wrap unset)");
    case RotaryWrap::kNotContinuous:
      return makeError(ErrorCode::kUnsupported, "the machine options say " + address +
                                                    " is not continuous, the machine says it is (contradiction)");
    case RotaryWrap::kSignedDirection:
      return makeError(ErrorCode::kUnsupported, "rotary wrap signed_direction for " + address +
                                                    " is not implemented (its meaning is not confirmed for this control)");
    case RotaryWrap::kUnwound: return target.value;
    case RotaryWrap::kShortestPath: {
      // r = (word - from) reduced to [-pi, pi]; IEEE basic operations and floor only.
      const double d = target.value - from;
      double k = d / kTwoPi;
      k = k + 0.5;
      k = std::floor(k);
      const double turns = k * kTwoPi;
      const double rr = d - turns;
      if (std::fabs(std::fabs(rr) - kTwoPi * 0.5) <= kHalfTurnTie)
        return makeError(ErrorCode::kUnsupported, "an absolute " + address +
                                                      " word half a turn away: the shortest path is either way");
      if (!std::isfinite(rr)) return makeError(ErrorCode::kUnsupported, address + " word is not finite");
      return from + rr;
    }
  }
  return makeError(ErrorCode::kInternal, "rotary wrap");
}

Result<std::vector<std::vector<JointLeg>>> RotaryMachineModel::plan(const JointValues& from, const JointValues& to,
                                                                    bool rapid) const {
  return planJointPaths(*kin_, opt_, from, to, rapid);
}

Result<std::vector<std::vector<JointLeg>>> planJointPaths(const KinematicModel& kin, const SimOptions& opt,
                                                          const JointValues& from, const JointValues& to, bool rapid) {
  const KinematicModel* kin_ = &kin;
  const SimOptions& opt_ = opt;
  for (const auto& a : kin.addresses())
    if (!from.count(a) || !to.count(a) || !std::isfinite(from.at(a)) || !std::isfinite(to.at(a)))
      return makeError(ErrorCode::kUnsupported, "the position of " + a + " is not known");
  std::vector<std::string> moving;
  bool rotaryMoves = false;
  for (const auto& a : kin_->addresses()) {
    if (from.at(a) == to.at(a)) continue;
    moving.push_back(a);
    if (kin_->link(static_cast<std::size_t>(kin_->linkOfAddress(a))).joint.type == JointType::kRotary) rotaryMoves = true;
  }
  const JointLeg straight{from, to};
  if (!rapid) {
    for (const auto& a : moving) {
      if (kin_->link(static_cast<std::size_t>(kin_->linkOfAddress(a))).joint.type != JointType::kRotary) continue;
      auto it = opt_.rotaryAxes.find(a);
      if (it == opt_.rotaryAxes.end() || it->second.interpolation != RotaryInterpolation::kJointLinear)
        return makeError(ErrorCode::kUnsupported, "how the control interpolates " + a +
                                                      " on a feed move is not known (rotary interpolation unset)");
    }
    return std::vector<std::vector<JointLeg>>{{straight}};
  }
  if (moving.size() <= 1) return std::vector<std::vector<JointLeg>>{{straight}};
  // Dog-leg: every moving joint at its own rapid rate, all starting together.
  auto dogLeg = [&]() -> Result<std::vector<JointLeg>> {
    struct Axis {
      std::string a;
      double rate, delta, time;
    };
    std::vector<Axis> ax;
    for (const auto& a : moving) {
      const double rate = kin_->link(static_cast<std::size_t>(kin_->linkOfAddress(a))).joint.rapidRate;
      if (!(rate > 0) || !std::isfinite(rate))
        return makeError(ErrorCode::kUnsupported, "no rapid rate for " + a + ": the path of the rapid is not known");
      const double delta = to.at(a) - from.at(a);
      ax.push_back({a, rate, delta, std::fabs(delta) / rate});
    }
    std::vector<double> times;
    for (const auto& x : ax) times.push_back(x.time);
    std::sort(times.begin(), times.end());
    times.erase(std::unique(times.begin(), times.end()), times.end());
    std::vector<JointLeg> legs;
    JointValues prev = from;
    for (double t : times) {
      JointValues q = from;
      for (const auto& x : ax) {
        if (x.time <= t) {
          q[x.a] = to.at(x.a);
        } else {
          const double step = x.rate * t;
          q[x.a] = from.at(x.a) + (x.delta < 0 ? -step : step);
        }
      }
      legs.push_back({prev, q});
      prev = q;
    }
    return legs;
  };
  if (!rotaryMoves) {
    // Linear axes only: the 3-axis rule, both paths (machine_sim.h "Motion paths").
    std::vector<std::vector<JointLeg>> out{{straight}};
    auto d = dogLeg();
    if (d.ok()) out.push_back(d.value());
    return out;
  }
  switch (opt_.rapidPath) {
    case RapidPath::kUnset:
      return makeError(ErrorCode::kUnsupported, "the path of a rapid that moves a rotary axis with other axes is not "
                                                "known (rapid path unset)");
    case RapidPath::kSynchronized: return std::vector<std::vector<JointLeg>>{{straight}};
    case RapidPath::kIndependentAxes: {
      auto d = dogLeg();
      if (!d.ok()) return d.error();
      return std::vector<std::vector<JointLeg>>{d.value()};
    }
  }
  return makeError(ErrorCode::kInternal, "rapid path");
}

Result<RotaryMotionResult> RotaryMachineModel::check(const RotaryMotion& mo) {
  RotaryMotionResult res;
  auto issue = [&](IssueKind kind, Severity sev, const std::string& msg) {
    Issue is;
    is.kind = kind;
    is.severity = sev;
    is.program = mo.program;
    is.line = mo.line;
    is.motionIndex = mo.motionIndex;
    is.message = msg;
    return is;
  };
  auto cannot = [&](const std::string& msg) {
    res.issues.push_back(issue(IssueKind::kCannotVerify, Severity::kCannotVerify, where(mo.program, mo.line) + ": " + msg));
    return res;
  };
  // 1. Targets.
  for (const auto& [a, t] : mo.targets)
    if (kin_->linkOfAddress(a) < 0) return cannot("the machine has no axis " + a);
  for (const auto& [a, v] : mo.from)
    if (kin_->linkOfAddress(a) < 0) return cannot("the start position names an axis " + a + " the machine does not have");
  JointValues to;
  for (const auto& a : kin_->addresses()) {
    auto f = mo.from.find(a);
    if (f == mo.from.end() || !std::isfinite(f->second)) return cannot("the start position of " + a + " is not known");
    const Joint& j = kin_->link(static_cast<std::size_t>(kin_->linkOfAddress(a))).joint;
    auto t = mo.targets.find(a);
    if (t == mo.targets.end()) {
      to[a] = f->second;
    } else if (j.type == JointType::kRotary) {
      auto v = resolveRotary(a, f->second, t->second);
      if (!v.ok()) return cannot(v.error().message);
      to[a] = v.value();
    } else {
      if (!std::isfinite(t->second.value)) return cannot(a + " target is not finite");
      to[a] = t->second.value;
    }
  }
  res.to = to;
  // 2. Travel (ends decide: the path is monotone in every joint).
  for (const auto& a : kin_->addresses()) {
    const Joint& j = kin_->link(static_cast<std::size_t>(kin_->linkOfAddress(a))).joint;
    if (j.type == JointType::kRotary && j.continuous) continue;
    if (j.type == JointType::kFixed) continue;
    const double v = to[a];
    const bool rot = j.type == JointType::kRotary;
    auto shown = [&](double x) { return rot ? fmt(x * kRadToDeg) + " deg" : fmt(x); };
    for (int side = 0; side < 2; ++side) {
      const bool over = side == 0 ? v > j.max + kLimitTol : v < j.min - kLimitTol;
      if (!over) continue;
      Issue is = issue(IssueKind::kAxisOverTravel, Severity::kError,
                       where(mo.program, mo.line) + ": " + a + " over-travel: " + a + " " + shown(v) + " is past the " +
                           (side == 0 ? "maximum " : "minimum ") + shown(side == 0 ? j.max : j.min));
      is.axis = a;
      is.value = v;
      is.limit = side == 0 ? j.max : j.min;
      for (const auto& b : kin_->addresses()) is.axes.push_back({b, to[b]});
      res.issues.push_back(std::move(is));
    }
  }
  // 3. Paths.
  auto paths = plan(mo.from, to, mo.rapid);
  if (!paths.ok()) return cannot(paths.error().message);
  // 4. Contact.
  SweepOptions so;
  so.contactClearance = mo.extraClearance;
  so.nearClearance = std::max(0.0, opt_.nearMissClearance - 1e-6) + mo.extraClearance;
  so.stepBound = opt_.nearMissClearance > 0 ? std::min(opt_.rotaryStepBound, opt_.nearMissClearance) : opt_.rotaryStepBound;
  so.floor = std::min(opt_.rotaryStepFloor, so.stepBound);
  so.maxSamples = opt_.rotaryMaxSamples;
  so.levelOne = !opt_.referencePath;
  std::vector<SweepBody> sb;
  for (const auto& b : bodies_) sb.push_back(b.sweep);
  auto bodyOf = [&](CollisionBodyId id) -> const Body* {
    for (const auto& b : bodies_)
      if (b.sweep.id == id) return &b;
    return nullptr;
  };
  for (const auto& path : paths.value()) {
    auto sw = sweepJointPath(*kin_, *world_, sb, ignored_, path, so);
    if (!sw.ok()) return sw.error();
    if (opt_.stats) {
      opt_.stats->rotarySamples += sw.value().stats.samples;
      opt_.stats->rotarySteps += sw.value().stats.steps;
      opt_.stats->rotaryLevel1Skipped += sw.value().stats.level1Skipped;
      opt_.stats->rotaryRefinements += sw.value().stats.refinements;
    }
    res.paths.push_back(path);
    for (const auto& f : sw.value().findings) {
      const Body* x = bodyOf(f.first);
      const Body* y = bodyOf(f.second);
      if (!x || !y) return makeError(ErrorCode::kInternal, "rotary model: finding for an unknown body");
      const bool swap = rolePriority(y->role) < rolePriority(x->role);
      const Body* mov = swap ? y : x;
      const Body* oth = swap ? x : y;
      const Vec3 pMov = swap ? f.pointSecond : f.pointFirst, pOth = swap ? f.pointFirst : f.pointSecond;
      const bool stock = mov->role == BodyRole::kStock || oth->role == BodyRole::kStock;
      const bool fixture = mov->role == BodyRole::kFixture || oth->role == BodyRole::kFixture;
      const std::string pair = mov->name + " / " + oth->name;
      Issue is;
      if (f.outcome == SweepOutcome::kNearMiss) {
        if (stock && mov->role == BodyRole::kFlutes) continue;   // cutting
        is = issue(IssueKind::kNearMiss, Severity::kWarning,
                   where(mo.program, mo.line) + ": near miss: " + pair + " " + fmt(f.distance) + " mm" +
                       (f.measured ? "" : " (lower bound between samples)"));
      } else if (f.outcome == SweepOutcome::kCannotVerify) {
        is = issue(IssueKind::kCannotVerify, Severity::kCannotVerify,
                   where(mo.program, mo.line) + ": the sampling bound could not rule out contact between " + pair +
                       " (lower bound " + fmt(f.distance) + " mm at the halving floor)");
      } else if (stock) {
        is = issue(IssueKind::kCannotVerify, Severity::kCannotVerify,
                   where(mo.program, mo.line) + ": " + pair +
                       " within contact on a rotary machine: stock removal and stock contact under rotation are not "
                       "decided yet (V12/V13)");
      } else {
        is = issue(fixture ? IssueKind::kFixtureContact : IssueKind::kMachineContact, Severity::kError,
                   where(mo.program, mo.line) + ": " + (fixture ? "fixture contact: " : "machine contact: ") + pair);
      }
      is.bodies = {mov->name, oth->name};
      is.roles = {mov->role, oth->role};
      is.distance = f.distance;
      for (const auto& a : kin_->addresses()) is.axes.push_back({a, f.at.at(a)});
      if (f.measured) {
        is.hasContactPoint = true;
        is.contactMachine = pOth;
        is.movingPointMachine = pMov;
      }
      res.issues.push_back(std::move(is));
    }
    if (sw.value().exhausted) {
      res.issues.push_back(issue(IssueKind::kCannotVerify, Severity::kCannotVerify,
                                 where(mo.program, mo.line) + ": the rotary sweep needs more than " +
                                     std::to_string(opt_.rotaryMaxSamples) + " samples"));
      return res;
    }
  }
  res.swept = true;
  return res;
}

}  // namespace cam::sim::machine
