// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
//
// Contact checks and stock for the NC replay on rotary machines (rotary_replay.h, card V13).
// Floating-point arithmetic written here is one IEEE operation per statement where it feeds
// the stock (tool poses, sample parameters, travel), and contraction is off for compilers that
// honour the pragmas, so the dexel stock is the same bits natively and in WebAssembly.
#if defined(__clang__)
#pragma clang fp contract(off)
#elif defined(_MSC_VER)
#pragma fp_contract(off)
#endif

#include "engine/sim/machine/rotary_replay.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <limits>
#include <map>
#include <set>

#include "engine/ports/stock_model.h"
#include "engine/sim/machine/tool_bodies.h"
#include "engine/stock/dexel/dexel_grid.h"
#include "engine/stock/dexel/dexel_stock.h"
#include "engine/stock/dexel/tool_body.h"
#include "engine/types/box.h"

namespace cam::sim::machine {
namespace {

constexpr double kRadToDeg = 57.29577951308232;
constexpr int kTravelChords = 32;          // chords of a leg for the tip travel estimate
constexpr long long kMaxCutSamples = 20000;   // zero-length cuts per rotating leg (fidelity only)
constexpr long long kMaxPieces = 100000;      // own-cut pieces per motion (fidelity only)

std::string fmt(double v) {
  char buf[48];
  std::snprintf(buf, sizeof buf, "%.4f", v);
  std::string s(buf);
  while (!s.empty() && s.back() == '0') s.pop_back();
  if (!s.empty() && s.back() == '.') s.pop_back();
  return s == "-0" ? "0" : s;
}

bool isLinearAddress(const std::string& a) { return a == "X" || a == "Y" || a == "Z"; }

// "X1 Y2 Z3 B90 C0": linear in mm, rotary in degrees (program units).
std::string axesText(const JointValues& q) {
  std::string s;
  for (const char* a : {"X", "Y", "Z"})
    if (auto it = q.find(a); it != q.end()) s += (s.empty() ? "" : " ") + std::string(a) + fmt(it->second);
  for (const auto& [a, v] : q)
    if (!isLinearAddress(a)) s += (s.empty() ? "" : " ") + a + fmt(v * kRadToDeg);
  return s;
}

std::vector<AxisPosition> axesOf(const JointValues& q) {
  std::vector<AxisPosition> out;
  for (const char* a : {"X", "Y", "Z"})
    if (auto it = q.find(a); it != q.end()) out.push_back({a, it->second});
  for (const auto& [a, v] : q)
    if (!isLinearAddress(a)) out.push_back({a, v});
  return out;
}

Box3 profileBox(const std::vector<Vec2>& p) {
  Box3 b;
  for (const auto& q : p) {
    b.expand({-q.x, -q.x, q.y});
    b.expand({q.x, q.x, q.y});
  }
  return b;
}

Box3 postBox(const Box3& b, const Frame& f) {
  Box3 out;
  for (int k = 0; k < 8; ++k)
    out.expand(f.toParent({k & 1 ? b.max.x : b.min.x, k & 2 ? b.max.y : b.min.y, k & 4 ? b.max.z : b.min.z}));
  return out;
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

int outcomeRank(SweepOutcome o) {
  switch (o) {
    case SweepOutcome::kNearMiss: return 0;
    case SweepOutcome::kCannotVerify: return 1;
    case SweepOutcome::kContact: return 2;
  }
  return 0;
}

// |v| with one operation per statement.
double length3(Vec3 v) {
  double r = v.x * v.x;
  double t = v.y * v.y;
  r = r + t;
  t = v.z * v.z;
  r = r + t;
  return std::sqrt(r);
}

// Joint values at parameter t of a straight joint-space leg (the leg's own ends at 0 and 1).
JointValues jointsAt(const JointLeg& leg, double t) {
  JointValues q;
  for (const auto& [a, f] : leg.from) {
    const double e = leg.to.at(a);
    if (t == 0.0) {
      q[a] = f;
    } else if (t == 1.0) {
      q[a] = e;
    } else {
      const double d = e - f;
      const double s = d * t;
      q[a] = f + s;
    }
  }
  return q;
}

bool turnsRotary(const KinematicModel& kin, const JointLeg& leg) {
  for (const auto& a : kin.addresses()) {
    const int li = kin.linkOfAddress(a);
    if (kin.link(static_cast<std::size_t>(li)).joint.type != JointType::kRotary) continue;
    if (!(leg.from.at(a) == leg.to.at(a))) return true;
  }
  return false;
}

// The dexel stock mesh is one closed box per merged run with its own 8 vertices; boxes touch but
// never overlap. The collision world welds exactly equal vertices, which joins touching boxes into
// a mesh whose shared edges are used twice. Each box (a connected component of the index graph) is
// grown by kBoxSeparation on every side, so no two boxes share a vertex: material only grows
// (conservative for contacts; far below the erosion), and distinct dexel coordinates differ by at
// least 1 um, so no gap closes.
constexpr double kBoxSeparation = 1e-4;  // mm
void separateBoxes(Mesh& m) {
  std::vector<std::uint32_t> parent(m.vertices.size());
  for (std::size_t i = 0; i < parent.size(); ++i) parent[i] = static_cast<std::uint32_t>(i);
  auto root = [&parent](std::uint32_t x) {
    while (parent[x] != x) {
      parent[x] = parent[parent[x]];
      x = parent[x];
    }
    return x;
  };
  for (std::size_t k = 0; k + 2 < m.indices.size(); k += 3)
    for (int e = 1; e < 3; ++e) {
      const std::uint32_t a = root(m.indices[k]);
      const std::uint32_t b = root(m.indices[k + e]);
      if (a != b) parent[std::max(a, b)] = std::min(a, b);
    }
  std::vector<Box3> box(m.vertices.size());
  std::vector<bool> seen(m.vertices.size(), false);
  for (std::size_t i = 0; i < m.vertices.size(); ++i) {
    const std::uint32_t r = root(static_cast<std::uint32_t>(i));
    const Vec3& p = m.vertices[i];
    if (!seen[r]) {
      box[r] = Box3{p, p};
      seen[r] = true;
      continue;
    }
    box[r].min = {std::min(box[r].min.x, p.x), std::min(box[r].min.y, p.y), std::min(box[r].min.z, p.z)};
    box[r].max = {std::max(box[r].max.x, p.x), std::max(box[r].max.y, p.y), std::max(box[r].max.z, p.z)};
  }
  auto grow = [](double v, double lo, double hi) {
    if (v <= lo) return v - kBoxSeparation;
    if (v >= hi) return v + kBoxSeparation;
    return v;
  };
  for (std::size_t i = 0; i < m.vertices.size(); ++i) {
    const Box3& b = box[root(static_cast<std::uint32_t>(i))];
    Vec3& p = m.vertices[i];
    p = {grow(p.x, b.min.x, b.max.x), grow(p.y, b.min.y, b.max.y), grow(p.z, b.min.z, b.max.z)};
  }
}

Mesh boxMesh(const Box3& b) {
  setup::Shape s;
  s.kind = setup::ShapeKind::kBox;
  s.box = b;
  return setup::tessellate(s).value();
}

CollisionGeometry revolved(const std::vector<Vec2>& p) {
  CollisionGeometry g;
  g.kind = CollisionGeometry::Kind::kRevolved;
  g.profile = p;
  return g;
}

}  // namespace

struct RotaryReplay::State {
  std::unique_ptr<stock::dexel::DexelStock> stock;
  SnapshotId current;
  std::uint64_t meshSnapshot = 0;   // snapshot the worlds' stock mesh was exported from
  long long meshThrough = -1;
  int meshIndex = 0;
  double meshVolume = 0.0;
};

RotaryReplay::RotaryReplay() = default;

Result<std::unique_ptr<RotaryReplay>> RotaryReplay::create(const ReplayInput& input, const CollisionWorldFactory& factory) {
  if (!input.machine || !input.kinematics || !input.snapshots)
    return makeError(ErrorCode::kInvalidArgument, "rotary replay: missing input");
  if (!factory) return makeError(ErrorCode::kInvalidArgument, "rotary replay: no collision world factory");
  std::unique_ptr<RotaryReplay> r(new RotaryReplay());
  r->in_ = input;
  const MachineDefinition& m = *input.machine;
  const KinematicModel& kin = *input.kinematics;
  r->spindle_ = kin.linkIndex(m.spindle.link);
  r->wp_ = kin.linkIndex(m.workpieceLink);
  if (r->spindle_ < 0 || r->wp_ < 0) return makeError(ErrorCode::kInvalidArgument, "rotary replay: no spindle or workpiece link");
  r->a_.cw = factory();
  r->b_.cw = factory();
  if (!r->a_.cw || !r->b_.cw) return makeError(ErrorCode::kInvalidArgument, "the collision world factory returned nothing");
  r->a_.label = "machine";
  r->b_.label = "stock";

  auto add = [&](World& w, const std::string& name, BodyRole role, Part part, int link, const CollisionGeometry& g,
                 const Frame& local, const Box3& box) -> Status {
    auto id = w.cw->addBody(name, g, link + 1);
    if (!id.ok()) return makeError(id.error().code, "collision world (" + w.label + "): body '" + name + "': " + id.error().message);
    Body b;
    b.name = name;
    b.role = role;
    b.part = part;
    b.sweep.id = id.value();
    b.sweep.link = link;
    b.sweep.local = local;
    b.sweep.localBox = box;
    b.sweep.group = link + 1;
    w.bodies.push_back(std::move(b));
    return Status::Ok();
  };
  for (const auto& b : m.bodies) {
    const int link = kin.linkIndex(b.link);
    if (link < 0) return makeError(ErrorCode::kInvalidArgument, "machine body '" + b.name + "' has no link");
    CollisionGeometry g;
    g.mesh = b.mesh;
    const BodyRole role = link == r->spindle_ ? BodyRole::kSpindleBody : BodyRole::kMachineBody;
    if (auto st = add(r->a_, b.name, role, Part::kNone, link, g, b.placement, bounds(b.mesh)); !st.ok()) return st.error();
    if (link == r->spindle_)
      if (auto st = add(r->b_, b.name, role, Part::kNone, link, g, b.placement, bounds(b.mesh)); !st.ok()) return st.error();
  }
  for (const auto& f : input.fixtures) {
    auto mesh = setup::tessellate(f.shape);
    if (!mesh.ok()) return makeError(mesh.error().code, "fixture '" + f.name + "': " + mesh.error().message);
    CollisionGeometry g;
    g.mesh = mesh.value();
    if (auto st = add(r->a_, f.name, BodyRole::kFixture, Part::kNone, r->wp_, g, input.partOnWorkpieceLink, bounds(g.mesh));
        !st.ok())
      return st.error();
  }
  {
    CollisionGeometry g;
    g.mesh = boxMesh(input.stockBox);   // the uncut dexel stock (rays clipped to the box)
    for (World* w : {&r->a_, &r->b_})
      if (auto st = add(*w, "stock", BodyRole::kStock, Part::kNone, r->wp_, g, input.partOnWorkpieceLink, bounds(g.mesh));
          !st.ok())
        return st.error();
  }
  {
    // Placeholder tool until setTool (never swept while no tool is known).
    ToolAssembly dummy;
    dummy.cutter.diameter = 1.0;
    dummy.cutter.fluteLength = 1.0;
    dummy.gaugeLength = 3.0;
    dummy.stickOut = 2.0;
    dummy.holder.profile = {{1.0, 0.0}, {1.0, 1.0}};
    auto prof = toolProfiles(dummy);
    if (!prof.ok()) return prof.error();
    const std::vector<Vec2>& p = prof.value().flutes;
    for (World* w : {&r->a_, &r->b_}) {
      if (auto st = add(*w, "flutes", BodyRole::kFlutes, Part::kFlutes, r->spindle_, revolved(p), Frame{}, profileBox(p));
          !st.ok())
        return st.error();
      if (auto st = add(*w, "shank", BodyRole::kShank, Part::kShank, r->spindle_, revolved(p), Frame{}, profileBox(p));
          !st.ok())
        return st.error();
      if (auto st = add(*w, "holder", BodyRole::kHolder, Part::kHolder, r->spindle_, revolved(p), Frame{}, profileBox(p));
          !st.ok())
        return st.error();
    }
  }
  // World A: rigidly connected links never pair; the tool and the spindle link's bodies meet
  // the stock in world B only.
  for (std::size_t i = 0; i < r->a_.bodies.size(); ++i)
    for (std::size_t j = i + 1; j < r->a_.bodies.size(); ++j) {
      const Body& x = r->a_.bodies[i];
      const Body& y = r->a_.bodies[j];
      const int la = x.sweep.link, lb = y.sweep.link;
      const bool rigid = la != lb && kin.rigidlyConnected(la, lb);
      const bool stockPair = (x.role == BodyRole::kStock && la != lb && lb == r->spindle_) ||
                             (y.role == BodyRole::kStock && la != lb && la == r->spindle_);
      if (!rigid && !stockPair) continue;
      if (auto st = r->a_.cw->ignorePair(x.sweep.id, y.sweep.id); !st.ok()) return st.error();
      r->a_.ignored.push_back({x.sweep.id, y.sweep.id});
    }
  // Stock.
  auto st = std::make_shared<State>();
  st->stock = std::make_unique<stock::dexel::DexelStock>(input.options.stockResolution);
  auto id = st->stock->createBox(input.stockBox);
  if (!id.ok()) return makeError(id.error().code, "dexel stock: " + id.error().message);
  st->current = id.value();
  st->meshSnapshot = id.value().value;
  auto grid = st->stock->snapshotGrid(st->current);
  if (!grid.ok()) return grid.error();
  st->meshVolume = stock::dexel::materialVolume(*grid.value());
  r->state_ = st;
  input.snapshots->push_back({0, -1, "initial", st->meshVolume});
  return r;
}

Status RotaryReplay::setTool(const ToolAssembly* tool) {
  toolOk_ = false;
  tool_.reset();
  if (!tool) return Status::Ok();
  auto prof = toolProfiles(*tool);
  if (!prof.ok()) return prof.error();
  // The dexel stock must be able to cut it (its own conservative tool bodies).
  if (auto cb = stock::dexel::cutterBodies(*tool, state_->stock->cornerTolerance()); !cb.ok())
    return makeError(cb.error().code, "the dexel stock cannot model the tool: " + cb.error().message);
  const MachineDefinition& m = *in_.machine;
  const Vec3 dir = normalized(m.spindle.toolDirection);
  Frame tl;
  tl.origin = m.spindle.gaugePoint + dir * tool->gaugeLength;
  tl.z = -dir;
  const Vec3 helper = std::fabs(tl.z.z) > 0.9 ? Vec3{0, 1, 0} : Vec3{0, 0, 1};
  tl.x = normalized(cross(helper, tl.z));
  tl.y = cross(tl.z, tl.x);
  const ToolProfiles& p = prof.value();
  hasShank_ = p.shank.has_value();
  for (World* w : {&a_, &b_}) {
    const bool eroded = w == &b_;
    for (auto& body : w->bodies) {
      if (body.part == Part::kNone) continue;
      std::vector<Vec2> prof2 = body.part == Part::kFlutes ? p.flutes
                                : body.part == Part::kHolder ? p.holder
                                : hasShank_ ? *p.shank
                                            : p.flutes;   // unused (not swept without a shank)
      if (eroded) {
        auto e = erodeProfile(prof2, in_.erosion, in_.erosion);
        if (!e.ok())
          return makeError(ErrorCode::kInvalidArgument, body.name + " is thinner than the stock resolution allows (" +
                                                            fmt(in_.erosion) + " mm)");
        prof2 = e.value();
      }
      if (auto st = w->cw->setGeometry(body.sweep.id, revolved(prof2)); !st.ok())
        return makeError(st.error().code, body.name + ": " + st.error().message);
      body.sweep.local = tl;
      body.sweep.localBox = profileBox(prof2);
    }
  }
  toolLocal_ = tl;
  // Own-cut pieces (machine_sim.cc ownCut): half the height of the lowest non-flute part.
  double gap = tool->stickOut;
  if (hasShank_ && tool->cutter.fluteLength > 0) gap = std::min(gap, tool->cutter.fluteLength);
  pieceLength_ = std::max(in_.options.stockResolution, std::min(5.0, 0.5 * gap));
  tool_ = *tool;
  toolOk_ = true;
  return Status::Ok();
}

Result<Frame> RotaryReplay::linkPose(const JointValues& q, int link) const {
  auto p = in_.kinematics->linkPoses(q);
  if (!p.ok()) return p.error();
  return p.value()[static_cast<std::size_t>(link)];
}

bool RotaryReplay::meshStale() const { return state_->current.value != state_->meshSnapshot; }

std::string RotaryReplay::stockLabel() const {
  return "dexel stock mesh " + std::to_string(state_->meshIndex) +
         (state_->meshThrough < 0 ? " (uncut)" : " (cut through motion " + std::to_string(state_->meshThrough) + ")");
}

std::uint64_t RotaryReplay::stockHash() const {
  if (broken_) return 0;
  auto g = state_->stock->snapshotGrid(state_->current);
  return g.ok() ? stock::dexel::contentHash(*g.value()) : 0;
}

Status RotaryReplay::refresh(const std::string& reason, long long throughMotion) {
  if (broken_) return Status::Ok();
  auto grid = state_->stock->snapshotGrid(state_->current);
  if (!grid.ok()) {
    broken_ = true;
    brokenWhy_ = "dexel snapshot: " + grid.error().message;
    return Status::Ok();
  }
  const double volume = stock::dexel::materialVolume(*grid.value());
  Mesh mesh = stock::dexel::stockMesh(*grid.value());
  ++state_->meshIndex;
  in_.snapshots->push_back({state_->meshIndex, throughMotion, reason, volume});
  state_->meshSnapshot = state_->current.value;
  state_->meshThrough = throughMotion;
  state_->meshVolume = volume;
  if (mesh.indices.empty()) {
    stockGone_ = true;
    return Status::Ok();
  }
  stockGone_ = false;
  separateBoxes(mesh);
  const Box3 box = bounds(mesh);
  CollisionGeometry g;
  g.mesh = std::move(mesh);
  for (World* w : {&a_, &b_})
    for (auto& body : w->bodies)
      if (body.role == BodyRole::kStock) {
        if (auto st = w->cw->setGeometry(body.sweep.id, g); !st.ok()) {
          broken_ = true;
          brokenWhy_ = "stock mesh into the collision world: " + st.error().message;
          return Status::Ok();
        }
        body.sweep.localBox = box;
      }
  return Status::Ok();
}

void RotaryReplay::toolChange(long long throughMotion) {
  if (broken_ || !meshStale()) return;
  auto grid = state_->stock->snapshotGrid(state_->current);
  if (!grid.ok()) {
    broken_ = true;
    brokenWhy_ = "dexel snapshot: " + grid.error().message;
    return;
  }
  if (std::fabs(stock::dexel::materialVolume(*grid.value()) - state_->meshVolume) > 1e-9)
    (void)refresh("tool change", throughMotion);
}

Status RotaryReplay::cut(const std::vector<JointLeg>& legs, bool rapid, long long motionIndex,
                         std::vector<StockIssue>* issues) {
  if (broken_ || !toolOk_) return Status::Ok();
  const KinematicModel& kin = *in_.kinematics;
  const Frame partInv = inverse(in_.partOnWorkpieceLink);
  // Tool tip and axis (tip toward holder) in part coordinates at joint values q.
  auto toolInPart = [&](const JointValues& q, Vec3& tip, Vec3& axis) -> Status {
    auto p = kin.linkPoses(q);
    if (!p.ok()) return p.error();
    const Frame& sp = p.value()[static_cast<std::size_t>(spindle_)];
    const Frame toPart = compose(partInv, inverse(p.value()[static_cast<std::size_t>(wp_)]));
    tip = toPart.toParent(sp.toParent(toolLocal_.origin));
    axis = toPart.directionToParent(sp.directionToParent(toolLocal_.z));
    return Status::Ok();
  };
  std::vector<stock::dexel::PosedMove> moves;
  const std::size_t index = motionIndex < 0 ? 0 : static_cast<std::size_t>(motionIndex);
  for (const auto& leg : legs) {
    Vec3 tipA, axisA, tipB, axisB;
    if (auto st = toolInPart(leg.from, tipA, axisA); !st.ok()) return st;
    if (!turnsRotary(kin, leg)) {
      // A translation relative to the workpiece link: one straight cut.
      if (auto st = toolInPart(leg.to, tipB, axisB); !st.ok()) return st;
      moves.push_back({tipA, tipB, axisA, rapid, index});
      continue;
    }
    // Rotating: the tool standing at sampled poses (see "THE RULE" in the header).
    double travel = 0.0;
    Vec3 prev = tipA;
    for (int k = 1; k <= kTravelChords; ++k) {
      const double t = static_cast<double>(k) / kTravelChords;
      Vec3 tip, axis;
      if (auto st = toolInPart(jointsAt(leg, t), tip, axis); !st.ok()) return st;
      const double d = length3(tip - prev);
      travel = travel + d;
      prev = tip;
    }
    const double step = in_.options.stockResolution / 4.0;
    const double want = std::ceil(travel / step);
    const long long n = std::clamp<long long>(std::isfinite(want) ? static_cast<long long>(std::min(want, 1e9)) : 1, 1,
                                              kMaxCutSamples);
    for (long long k = 0; k <= n; ++k) {
      const double t = k == n ? 1.0 : static_cast<double>(k) / static_cast<double>(n);
      Vec3 tip, axis;
      if (auto st = toolInPart(jointsAt(leg, t), tip, axis); !st.ok()) return st;
      moves.push_back({tip, tip, axis, rapid, index});
    }
  }
  if (moves.empty()) return Status::Ok();
  auto res = state_->stock->cutPosed(state_->current, moves, *tool_);
  if (!res.ok()) {
    broken_ = true;
    brokenWhy_ = "dexel cut: " + res.error().message;
    return Status::Ok();
  }
  const SnapshotId old = state_->current;
  state_->current = res.value().snapshot;
  (void)state_->stock->release(old);
  if (issues)
    for (const auto& is : res.value().issues) issues->push_back(is);
  return Status::Ok();
}

Result<std::vector<RotaryReplay::Finding>> RotaryReplay::sweepWorld(int world, const std::vector<JointLeg>& legs,
                                                                    double extra, bool flutesVsStock, bool onlyNonFlute) {
  World& w = world == 0 ? a_ : b_;
  std::vector<SweepBody> sb;
  std::vector<const Body*> used;
  const Body* flutes = nullptr;
  const Body* stockBody = nullptr;
  for (const auto& b : w.bodies) {
    if (b.role == BodyRole::kStock) {
      stockBody = &b;
      if (stockGone_) continue;
    }
    if (b.part == Part::kFlutes) flutes = &b;
    if (b.part == Part::kShank && !hasShank_) continue;
    if (b.part == Part::kFlutes && onlyNonFlute) continue;
    if (b.part != Part::kNone && !toolOk_) continue;
    sb.push_back(b.sweep);
    used.push_back(&b);
  }
  std::vector<Finding> out;
  if (sb.size() < 2 || legs.empty()) return out;
  auto ignored = w.ignored;
  if (world == 1 && !flutesVsStock && flutes && stockBody) ignored.push_back({flutes->sweep.id, stockBody->sweep.id});
  const SimOptions& o = in_.options;
  SweepOptions so;
  so.contactClearance = extra;
  so.nearClearance = std::max(0.0, o.nearMissClearance - 1e-6) + extra;
  so.stepBound = o.nearMissClearance > 0 ? std::min(o.rotaryStepBound, o.nearMissClearance) : o.rotaryStepBound;
  so.floor = std::min(o.rotaryStepFloor, so.stepBound);
  so.maxSamples = o.rotaryMaxSamples;
  so.levelOne = !o.referencePath;
  auto r = sweepJointPath(*in_.kinematics, *w.cw, sb, ignored, legs, so);
  if (!r.ok()) return makeError(r.error().code, w.label + ": " + r.error().message);
  if (o.stats) {
    o.stats->rotarySamples += r.value().stats.samples;
    o.stats->rotarySteps += r.value().stats.steps;
    o.stats->rotaryLevel1Skipped += r.value().stats.level1Skipped;
    o.stats->rotaryRefinements += r.value().stats.refinements;
  }
  auto bodyOf = [&](CollisionBodyId id) -> const Body* {
    for (const Body* b : used)
      if (b->sweep.id == id) return b;
    return nullptr;
  };
  for (const auto& f : r.value().findings) {
    const Body* x = bodyOf(f.first);
    const Body* y = bodyOf(f.second);
    if (!x || !y) return makeError(ErrorCode::kInternal, "rotary replay: finding for an unknown body");
    Finding fd;
    fd.world = world;
    fd.pair = f;
    const bool swap = rolePriority(y->role) < rolePriority(x->role);
    fd.moving = swap ? y : x;
    fd.other = swap ? x : y;
    if (swap) std::swap(fd.pair.pointFirst, fd.pair.pointSecond);   // pointFirst: on the moving body
    out.push_back(fd);
  }
  if (r.value().exhausted) {
    // Marked by a finding without bodies (reported as "cannot verify" by motion()).
    Finding fd;
    fd.world = world;
    fd.pair.outcome = SweepOutcome::kCannotVerify;
    out.push_back(fd);
  }
  return out;
}

Result<std::vector<Issue>> RotaryReplay::motion(const ReplayMotion& mo) {
  if (!toolOk_) return makeError(ErrorCode::kInternal, "rotary replay: motion without a tool");
  const bool flutesStock = mo.rapid || mo.positioning;
  const long long mi = mo.motionIndex;
  auto a = sweepWorld(0, mo.legs, mo.extraClearance, flutesStock, false);
  if (!a.ok()) return a.error();
  auto b = sweepWorld(1, mo.legs, mo.extraClearance, flutesStock, false);
  if (!b.ok()) return b.error();
  std::vector<Finding> fa = std::move(a).value(), fb = std::move(b).value();
  auto touchesStock = [](const Finding& f) {
    return f.moving && (f.moving->role == BodyRole::kStock || f.other->role == BodyRole::kStock);
  };
  bool stockA = false;
  for (const auto& f : fa) stockA = stockA || touchesStock(f);
  const bool stockB = std::any_of(fb.begin(), fb.end(), touchesStock);
  std::string decided = stockLabel() + ", current";
  // Confirmation on the current stock (a mesh older than the stock holds more material).
  if ((stockA || stockB) && !broken_ && meshStale()) {
    if (auto st = refresh("confirm", mi - 1); !st.ok()) return st.error();
    if (!broken_) {
      if (stockA) {
        auto again = sweepWorld(0, mo.legs, mo.extraClearance, flutesStock, false);
        if (!again.ok()) return again.error();
        fa = std::move(again).value();
      }
      if (stockB) {
        auto again = sweepWorld(1, mo.legs, mo.extraClearance, flutesStock, false);
        if (!again.ok()) return again.error();
        fb = std::move(again).value();
      }
      decided = stockLabel() + ", current";
    }
  }
  // Own cut (feed moves): a non-flute contact with the stock, checked piece by piece against the
  // stock after this motion's own cut up to the piece (see the header).
  if (!flutesStock && !broken_ && !stockGone_) {
    bool need = false;
    for (const auto& f : fb)
      need = need || (f.moving && f.pair.outcome != SweepOutcome::kNearMiss && f.moving->part != Part::kFlutes);
    if (need) {
      std::vector<JointLeg> pieces;
      const Frame partInv = inverse(in_.partOnWorkpieceLink);
      for (const auto& leg : mo.legs) {
        // Tip travel in the part frame over the leg (32 chords), for the piece count.
        double travel = 0.0;
        Vec3 prev;
        for (int k = 0; k <= kTravelChords; ++k) {
          const JointValues q = jointsAt(leg, static_cast<double>(k) / kTravelChords);
          auto p = in_.kinematics->linkPoses(q);
          if (!p.ok()) return p.error();
          const Frame toPart = compose(partInv, inverse(p.value()[static_cast<std::size_t>(wp_)]));
          const Vec3 tip = toPart.toParent(p.value()[static_cast<std::size_t>(spindle_)].toParent(toolLocal_.origin));
          if (k > 0) travel = travel + length3(tip - prev);
          prev = tip;
        }
        const double want = std::ceil(travel / pieceLength_);
        const long long n = std::clamp<long long>(std::isfinite(want) ? static_cast<long long>(std::min(want, 1e9)) : 1,
                                                  1, kMaxPieces);
        for (long long k = 0; k < n; ++k) {
          const double t0 = static_cast<double>(k) / static_cast<double>(n);
          const double t1 = k + 1 == n ? 1.0 : static_cast<double>(k + 1) / static_cast<double>(n);
          pieces.push_back({jointsAt(leg, t0), jointsAt(leg, t1)});
        }
      }
      using PairKey = std::pair<CollisionBodyId, CollisionBodyId>;
      std::map<PairKey, Finding> first;
      bool exhausted = false;
      for (std::size_t k = 0; k < pieces.size(); ++k) {
        if (k > 0)
          if (auto st = cut({pieces[k - 1]}, false, mi, nullptr); !st.ok()) return st.error();
        if (auto st = refresh("own cut", mi - 1); !st.ok()) return st.error();
        if (broken_ || stockGone_) break;
        auto again = sweepWorld(1, {pieces[k]}, mo.extraClearance, false, true);
        if (!again.ok()) return again.error();
        for (const auto& f : again.value()) {
          if (!f.moving) {
            exhausted = true;
            continue;
          }
          const PairKey key{f.pair.first, f.pair.second};
          auto it = first.find(key);
          if (it == first.end()) first.emplace(key, f);
          else if (outcomeRank(f.pair.outcome) > outcomeRank(it->second.pair.outcome)) it->second = f;
        }
      }
      if (!broken_) {
        std::vector<Finding> kept;
        for (const auto& f : fb)
          if (f.moving && f.moving->part == Part::kFlutes) kept.push_back(f);
        for (const auto& [k, f] : first) kept.push_back(f);
        if (exhausted) {
          Finding fd;
          fd.world = 1;
          fd.pair.outcome = SweepOutcome::kCannotVerify;
          kept.push_back(fd);
        }
        fb = kept;
        decided = "dexel stock after motion " + std::to_string(mi - 1) + " plus this motion's own cut, in " +
                  std::to_string(pieces.size()) + " pieces of at most " + fmt(pieceLength_) + " mm";
      }
    }
  }
  // Issues.
  std::vector<Issue> issues;
  bool untrackedReported = false;
  const std::string note = mo.positioning ? " [positioning feed: checked as a rapid]" : "";
  for (const auto* list : {&fa, &fb}) {
    for (const auto& f : *list) {
      Issue is;
      if (!f.moving) {
        is.kind = IssueKind::kCannotVerify;
        is.severity = Severity::kCannotVerify;
        is.message = "cannot verify: the rotary sweep (" + std::string(f.world == 0 ? "machine" : "stock") +
                     " bodies) needs more than " + std::to_string(in_.options.rotaryMaxSamples) + " samples";
        issues.push_back(is);
        continue;
      }
      const Body& mov = *f.moving;
      const Body& oth = *f.other;
      const bool stock = mov.role == BodyRole::kStock || oth.role == BodyRole::kStock;
      const bool fixture = mov.role == BodyRole::kFixture || oth.role == BodyRole::kFixture;
      const std::string pair = mov.name + " / " + oth.name;
      const std::string at = " at " + axesText(f.pair.at);
      if (stock && broken_) {
        if (untrackedReported) continue;
        untrackedReported = true;
        is.kind = IssueKind::kCannotVerify;
        is.severity = Severity::kCannotVerify;
        is.message = "cannot verify: stock contact found (" + pair + ") but the stock is not tracked (" + brokenWhy_ + ")";
      } else if (f.pair.outcome == SweepOutcome::kNearMiss) {
        if (stock && (mov.part == Part::kFlutes || mov.part == Part::kShank)) continue;   // cutting / in its cut
        is.kind = IssueKind::kNearMiss;
        is.severity = Severity::kWarning;
        is.message = std::string(issueKindName(is.kind)) + ": " + pair + " within " + fmt(f.pair.distance) + " mm" +
                     (f.pair.measured ? "" : " (lower bound between samples)") + at + note;
      } else if (f.pair.outcome == SweepOutcome::kCannotVerify) {
        is.kind = IssueKind::kCannotVerify;
        is.severity = Severity::kCannotVerify;
        is.message = "cannot verify: the sampling bound could not rule out contact between " + pair + " (lower bound " +
                     fmt(f.pair.distance) + " mm at the halving floor)" + at;
      } else {
        if (f.world == 1) {
          is.kind = mov.part == Part::kFlutes   ? IssueKind::kRapidIntoStock
                    : mov.part == Part::kShank  ? IssueKind::kShankContact
                    : mov.part == Part::kHolder ? IssueKind::kHolderContact
                                                : IssueKind::kSpindleContact;
        } else {
          is.kind = fixture ? IssueKind::kFixtureContact : IssueKind::kMachineContact;
        }
        is.severity = Severity::kError;
        is.message = std::string(issueKindName(is.kind)) + ": " + pair + at + note;
      }
      is.bodies = {mov.name, oth.name};
      is.roles = {mov.role, oth.role};
      is.distance = f.pair.distance;
      is.axes = axesOf(f.pair.at);
      if (stock) is.stockSnapshot = broken_ ? "not tracked" : decided;
      if (f.pair.measured && !(stock && broken_)) {
        auto wp = linkPose(f.pair.at, wp_);
        if (!wp.ok()) return wp.error();
        const Frame wpInv = inverse(wp.value());
        is.hasContactPoint = true;
        is.contactMachine = f.pair.pointSecond;
        is.movingPointMachine = f.pair.pointFirst;
        is.contactWork = wpInv.toParent(is.contactMachine) - mo.workZero;
        is.movingPointWork = wpInv.toParent(is.movingPointMachine) - mo.workZero;
      }
      issues.push_back(std::move(is));
    }
  }
  // Cut the motion into the stock; the dexel's own checks are the second check.
  std::vector<StockIssue> found;
  if (auto st = cut(mo.cutLegs, flutesStock, mi, &found); !st.ok()) return st.error();
  std::set<int> kinds;
  for (const auto& s : found) {
    const int k = static_cast<int>(s.kind);
    if (kinds.count(k)) continue;
    kinds.insert(k);
    Issue is;
    is.severity = Severity::kError;
    is.kind = s.kind == StockIssue::Kind::kRapidIntoStock    ? IssueKind::kDexelRapidIntoStock
              : s.kind == StockIssue::Kind::kHolderCollision ? IssueKind::kDexelHolderContact
                                                             : IssueKind::kDexelShankContact;
    is.bodies = {s.kind == StockIssue::Kind::kHolderCollision  ? "holder"
                 : s.kind == StockIssue::Kind::kShankCollision ? "shank"
                                                               : "flutes",
                 "stock"};
    is.roles = {s.kind == StockIssue::Kind::kHolderCollision  ? BodyRole::kHolder
                : s.kind == StockIssue::Kind::kShankCollision ? BodyRole::kShank
                                                              : BodyRole::kFlutes,
                BodyRole::kStock};
    is.stockSnapshot = "dexel stock (second check)";
    is.message = std::string("dexel stock check: ") + issueKindName(is.kind) + note;
    issues.push_back(std::move(is));
  }
  if (broken_) return issues;
  // Volume-based refresh, checked every stockCommitMotions motions (as V4's height map).
  if (++sinceVolumeCheck_ >= in_.options.stockCommitMotions) {
    sinceVolumeCheck_ = 0;
    auto grid = state_->stock->snapshotGrid(state_->current);
    if (grid.ok() && state_->meshVolume - stock::dexel::materialVolume(*grid.value()) >= in_.options.stockRefreshVolume)
      if (auto st = refresh("volume", mi); !st.ok()) return st.error();
  }
  return issues;
}

bool RotaryReplay::verticallySeparated(const std::vector<JointValues>& points, std::string& why) const {
  const KinematicModel& kin = *in_.kinematics;
  for (const auto& a : kin.addresses()) {
    bool unknown = false;
    for (const auto& p : points) {
      auto it = p.find(a);
      unknown = unknown || it == p.end() || std::isnan(it->second);
    }
    if (!unknown) continue;
    const Joint& j = kin.link(static_cast<std::size_t>(kin.linkOfAddress(a))).joint;
    if (j.type != JointType::kLinear || std::fabs(j.axis.z) > 1e-12) {
      why = a + " position unknown";
      return false;
    }
  }
  // Machine-Z range of every body over the points (unknown horizontal axes at 0).
  std::vector<double> lo(a_.bodies.size(), std::numeric_limits<double>::infinity());
  std::vector<double> hi(a_.bodies.size(), -std::numeric_limits<double>::infinity());
  for (const auto& p : points) {
    JointValues q;
    for (const auto& a : kin.addresses()) {
      auto it = p.find(a);
      q[a] = it == p.end() || std::isnan(it->second) ? 0.0 : it->second;
    }
    auto poses = kin.linkPoses(q);
    if (!poses.ok()) {
      why = poses.error().message;
      return false;
    }
    for (std::size_t i = 0; i < a_.bodies.size(); ++i) {
      const Body& b = a_.bodies[i];
      const Box3 box = postBox(b.sweep.localBox, compose(poses.value()[static_cast<std::size_t>(b.sweep.link)], b.sweep.local));
      lo[i] = std::min(lo[i], box.min.z);
      hi[i] = std::max(hi[i], box.max.z);
    }
  }
  for (std::size_t i = 0; i < a_.bodies.size(); ++i)
    for (std::size_t j = i + 1; j < a_.bodies.size(); ++j) {
      const Body& x = a_.bodies[i];
      const Body& y = a_.bodies[j];
      const int la = x.sweep.link, lb = y.sweep.link;
      if (la == lb || kin.rigidlyConnected(la, lb)) continue;
      bool skip = false;
      for (const Body* b : {&x, &y}) {
        if (b->role == BodyRole::kStock && stockGone_) skip = true;
        if (b->part == Part::kShank && !hasShank_) skip = true;
        if (b->part != Part::kNone && !toolOk_) skip = true;
      }
      if (skip) continue;
      const double gap = std::max(lo[i] - hi[j], lo[j] - hi[i]);
      if (!(gap > in_.options.nearMissClearance)) {
        why = "the start position is unknown (an axis not established, e.g. after M06 or at program start) and " +
              x.name + " / " + y.name + " come within " + fmt(std::max(gap, 0.0)) + " mm vertically";
        return false;
      }
    }
  return true;
}

}  // namespace cam::sim::machine
