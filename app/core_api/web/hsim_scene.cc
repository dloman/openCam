// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
//
// hsim display data (C API version 3). Display only: see hsim_scene.h. Nothing in this file
// decides what the browser reports as an issue or as "verified".
#include "app/core_api/web/hsim_scene.h"

#include <algorithm>
#include <charconv>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <limits>
#include <map>
#include <tuple>
#include <utility>

#include "app/core_api/web/json_write.h"
#include "engine/adapters/fcl/fcl_collision_world.h"
#include "engine/sim/machine/heightmap_mesh.h"
#include "engine/sim/machine/tool_bodies.h"
#include "engine/stock/heightmap/heightmap_stock.h"

namespace cam::hsim {
namespace {

namespace su = ::cam::sim::setup;
namespace sm = ::cam::sim::machine;
using Q = std::array<double, 3>;

constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();
constexpr const char* kAxis[3] = {"X", "Y", "Z"};
constexpr double kArcChordTolerance = 0.01;     // mm, display chords of arcs
constexpr int kMaxArcChords = 720;
constexpr double kRevolvedOversize = 0.05;      // mm, display tessellation of tool parts
constexpr double kStockCellBudget = 100000.0;   // display height-map cells
constexpr double kMinStockResolution = 0.5;     // mm
constexpr int kMaxStockSnapshots = 24;          // tool-change snapshots kept (plus initial, final)

bool known(double v) { return !std::isnan(v); }
double comp(Vec3 v, int a) { return a == 0 ? v.x : a == 1 ? v.y : v.z; }
Vec3 vecOf(const Q& q) { return {q[0], q[1], q[2]}; }

using json::num;
using json::str;
using json::vec;

const char* typeName(BlobWriter::Type t) {
  switch (t) {
    case BlobWriter::Type::kU8: return "u8";
    case BlobWriter::Type::kI32: return "i32";
    case BlobWriter::Type::kU32: return "u32";
    case BlobWriter::Type::kF32: return "f32";
    case BlobWriter::Type::kF64: return "f64";
  }
  return "u8";
}

std::size_t typeSize(BlobWriter::Type t) {
  switch (t) {
    case BlobWriter::Type::kU8: return 1;
    case BlobWriter::Type::kI32:
    case BlobWriter::Type::kU32:
    case BlobWriter::Type::kF32: return 4;
    case BlobWriter::Type::kF64: return 8;
  }
  return 1;
}

// Points of an arc after its start point, in work coordinates, following the interpreter's plane
// mapping (same as app/web/path_model.js tessellateArc).
std::vector<Vec3> arcPoints(const sim::Motion& m) {
  auto split = [&](Vec3 p, double& u, double& v, double& w) {
    if (m.plane == Plane::kXY) { u = p.x; v = p.y; w = p.z; }
    else if (m.plane == Plane::kXZ) { u = p.z; v = p.x; w = p.y; }
    else { u = p.y; v = p.z; w = p.x; }
  };
  auto join = [&](double u, double v, double w) -> Vec3 {
    if (m.plane == Plane::kXY) return {u, v, w};
    if (m.plane == Plane::kXZ) return {v, w, u};
    return {w, u, v};
  };
  double su_, sv, sw, eu, ev, ew, cu, cv, cw;
  split(m.from, su_, sv, sw);
  split(m.to, eu, ev, ew);
  split(m.center, cu, cv, cw);
  const double r = std::hypot(su_ - cu, sv - cv);
  const double a0 = std::atan2(sv - cv, su_ - cu);
  const double a1 = std::atan2(ev - cv, eu - cu);
  double sweep = a1 - a0;
  constexpr double kTwoPi = 6.283185307179586;
  if (m.ccw) {
    while (sweep <= 1e-12) sweep += kTwoPi;
  } else {
    while (sweep >= -1e-12) sweep -= kTwoPi;
  }
  const double step = r > kArcChordTolerance ? 2 * std::acos(1 - kArcChordTolerance / r) : 1.5707963267948966;
  const int n = std::min(kMaxArcChords, std::max(4, static_cast<int>(std::ceil(std::fabs(sweep) / step))));
  std::vector<Vec3> pts;
  pts.reserve(static_cast<std::size_t>(n));
  for (int i = 1; i <= n; ++i) {
    if (i == n) { pts.push_back(m.to); break; }
    const double t = static_cast<double>(i) / n;
    const double a = a0 + sweep * t;
    pts.push_back(join(cu + r * std::cos(a), cv + r * std::sin(a), sw + (ew - sw) * t));
  }
  return pts;
}

bool knownAll(Vec3 v) { return known(v.x) && known(v.y) && known(v.z); }

const char* offsetChangeKindName(sim::OffsetChangeKind k) {
  switch (k) {
    case sim::OffsetChangeKind::kWorkOffset: return "work_offset";
    case sim::OffsetChangeKind::kToolLength: return "tool_length";
    case sim::OffsetChangeKind::kToolLengthWear: return "tool_length_wear";
    case sim::OffsetChangeKind::kDiameter: return "diameter";
    case sim::OffsetChangeKind::kDiameterWear: return "diameter_wear";
    case sim::OffsetChangeKind::kLocalShift: return "local_shift";
    case sim::OffsetChangeKind::kG92Shift: return "g92_shift";
  }
  return "work_offset";
}

Mesh transformed(const Mesh& m, const Frame& f) {
  Mesh out;
  out.indices = m.indices;
  out.vertices.reserve(m.vertices.size());
  for (const Vec3& v : m.vertices) out.vertices.push_back(f.toParent(v));
  return out;
}

}  // namespace

// ---- BlobWriter -----------------------------------------------------------------------------

void BlobWriter::add(const std::string& name, Type type, const void* data, std::size_t count) {
  while (bytes_.size() % 8) bytes_.push_back(0);
  const std::size_t offset = bytes_.size();
  const std::size_t n = count * typeSize(type);
  bytes_.resize(offset + n);
  if (n) std::memcpy(bytes_.data() + offset, data, n);
  entries_.push_back({name, type, offset, count});
}

void BlobWriter::addMesh(const std::string& prefix, const Mesh& mesh, Vec3 offset) {
  std::vector<float> p;
  p.reserve(mesh.vertices.size() * 3);
  for (const Vec3& v : mesh.vertices) {
    p.push_back(static_cast<float>(v.x + offset.x));
    p.push_back(static_cast<float>(v.y + offset.y));
    p.push_back(static_cast<float>(v.z + offset.z));
  }
  addF32(prefix + "/positions", p);
  addU32(prefix + "/indices", mesh.indices);
}

std::string BlobWriter::json() const {
  std::string o;
  o += "{\"byteLength\":" + std::to_string(bytes_.size()) + ",\"arrays\":[";
  for (std::size_t k = 0; k < entries_.size(); ++k) {
    const Entry& e = entries_[k];
    if (k) o += ',';
    o += "{\"name\":";
    str(o, e.name);
    o += ",\"type\":\"";
    o += typeName(e.type);
    o += "\",\"offset\":" + std::to_string(e.offset) + ",\"length\":" + std::to_string(e.count) + '}';
  }
  o += "]}";
  return o;
}

// ---- Scene ----------------------------------------------------------------------------------

std::vector<Frame> Scene::poses(const Q& q) const {
  auto p = kin_->linkPoses({{"X", q[0]}, {"Y", q[1]}, {"Z", q[2]}});
  return p.ok() ? p.value() : std::vector<Frame>(kin_->linkCount());
}

Vec3 Scene::gaugeInWorkpiece(const Q& q) const {
  const auto p = poses(q);
  const Vec3 g = p[static_cast<std::size_t>(spindle_)].toParent(in_->setup->machine.machine.spindle.gaugePoint);
  return sm::inverse(p[static_cast<std::size_t>(wp_)]).toParent(g);
}

Frame Scene::toolLocal(double gaugeLength) const {
  // Same frame as machine_sim's tool bodies: origin at the tip, +z from the tip to the spindle.
  const Spindle& sp = in_->setup->machine.machine.spindle;
  const Vec3 dir = normalized(sp.toolDirection);
  Frame f;
  f.origin = sp.gaugePoint + dir * gaugeLength;
  f.z = -dir;
  const Vec3 helper = std::fabs(f.z.z) > 0.9 ? Vec3{0, 1, 0} : Vec3{0, 0, 1};
  f.x = normalized(cross(helper, f.z));
  f.y = cross(f.z, f.x);
  return f;
}

Vec3 Scene::tipInWorkpiece(const Q& q, double gaugeLength) const {
  const auto p = poses(q);
  const Vec3 tip = p[static_cast<std::size_t>(spindle_)].toParent(toolLocal(gaugeLength).origin);
  return sm::inverse(p[static_cast<std::size_t>(wp_)]).toParent(tip);
}

double Scene::gaugeOf(int tool) const {
  if (!in_->assemblies) return 0.0;
  auto it = in_->assemblies->find(tool);
  return it == in_->assemblies->end() ? 0.0 : it->second.gaugeLength;
}

Scene Scene::build(const SceneInput& in) {
  Scene s = begin(in);
  if (s.streaming_ && in.sim)
    for (const sm::SweptPath& p : in.sim->sweptPaths) s.addSweptPath(p);
  s.finish();
  return s;
}

Scene Scene::begin(const SceneInput& in) {
  Scene s;
  s.in_ = &in;
  const su::JobFile& job = in.setup->job;
  const MachineDefinition& md = in.setup->machine.machine;
  const std::size_t n = in.interp ? in.interp->motions.size() : 0;
  s.t0_.assign(n, 0.0);
  s.t1_.assign(n, 0.0);
  s.motionSegStart_.assign(n + 1, 0);

  if (!hasKinematics(md)) {
    s.notes_.push_back("the machine file has no kinematic tree: the machine is not drawn");
  } else if (auto k = sm::KinematicModel::create(md); !k.ok()) {
    s.notes_.push_back("machine kinematics: " + k.error().message + "; the machine is not drawn");
  } else {
    s.kin_.emplace(std::move(k).value());
    const bool xyz = s.kin_->pureTranslation() && s.kin_->addresses().size() == 3 && s.kin_->linkOfAddress("X") >= 0 &&
                     s.kin_->linkOfAddress("Y") >= 0 && s.kin_->linkOfAddress("Z") >= 0;
    s.spindle_ = s.kin_->linkIndex(md.spindle.link);
    s.wp_ = s.kin_->linkIndex(md.workpieceLink);
    if (!xyz || s.spindle_ < 0 || s.wp_ < 0) {
      s.notes_.push_back("only machines whose moving joints are linear X, Y and Z are drawn moving so far");
    } else {
      s.kinematic_ = true;
      for (int a = 0; a < 3; ++a)
        s.rapid_[a] = s.kin_->link(static_cast<std::size_t>(s.kin_->linkOfAddress(kAxis[a]))).joint.rapidRate;
    }
    for (std::size_t i = 0; i < s.kin_->linkCount(); ++i) s.links_.push_back(s.kin_->link(i));
  }
  if (s.kinematic_) {
    // Part zero as V4 places it (machine_sim.h, "Part zero"): the gauge point at machine
    // (offset.x, offset.y, offset.z + S), S = the setter top Z when tool lengths were touched off
    // on a table setter, else 0.
    const double setter = job.toolLengthReference.offset();
    for (const su::WorkOffset& w : job.workOffsets)
      s.partZero_[w.code] = s.gaugeInWorkpiece({w.value.x, w.value.y, w.value.z + setter});
    auto it = s.partZero_.find(job.setupWcs);
    if (it != s.partZero_.end()) {
      s.setupOrigin_ = it->second;
    } else {
      s.setupOrigin_ = s.gaugeInWorkpiece({0, 0, 0});
      s.notes_.push_back("the setup work offset " + job.setupWcs +
                         " is not set: stock and fixtures are drawn at machine zero");
    }
  }
  if (in.interp && s.kinematic_) {
    // Ready for V4's swept paths. Tool changes: InterpEvent kToolChange, from V4's pass-through
    // copy when its result is already there (build()), else from the interpreter (streaming;
    // MachineSimResult::events is InterpResult::events unchanged).
    s.streaming_ = true;
    TimelineState& st = s.tl_;
    st.segEnd.assign(n, 0);
    for (const sim::InterpEvent& e : in.sim ? in.sim->events : in.interp->events)
      if (e.kind == sim::EventKind::kToolChange) st.changes.push_back(&e);
  }
  return s;
}

void Scene::addSweptPath(const sm::SweptPath& path) {
  if (!streaming_) return;
  stepTimeline(&path);
}

void Scene::finish() {
  const SceneInput& in = *in_;
  const su::JobFile& job = in.setup->job;
  if (in.interp) {
    buildTimeline();
    applyEstimate();
  }
  streaming_ = false;
  tl_ = TimelineState();
  if (kinematic_) {
    // The uncut stock is drawn even when nothing ran (interpreter stopped).
    su::Shape shape;
    shape.kind = su::ShapeKind::kBox;
    shape.box = job.stock;
    if (auto mesh = su::tessellate(shape); mesh.ok()) {
      stock_.push_back({-1, 0.0, "initial", mesh.value()});
      if (in.assemblies && in.interp) buildStock();
    } else {
      notes_.push_back("stock: " + mesh.error().message);
    }
  }
}

// Paced duration of one display segment (see hsim_scene.h, "Timing"); mapped onto the V8
// estimate afterwards by applyEstimate().
double Scene::segmentSeconds(const Q& from, const Q& to, SegmentKind k, double feed) const {
  const DisplayPacing& tm = in_->timing;
  if (k == SegmentKind::kRapid || k == SegmentKind::kHome || k == SegmentKind::kToolChangeMove ||
      k == SegmentKind::kMachineCoordinates) {
    double s = 0.0;
    for (int a = 0; a < 3; ++a) s = std::max(s, std::fabs(to[a] - from[a]) / (rapid_[a] > 0 ? rapid_[a] : tm.fallbackRapid) * 60.0);
    return s;
  }
  const double len = std::hypot(to[0] - from[0], to[1] - from[1], to[2] - from[2]);
  return len / (feed > 0 ? feed : tm.fallbackFeed) * 60.0;
}

void Scene::buildTimeline() {
  const auto& motions = in_->interp->motions;
  const std::size_t n = motions.size();

  if (!kinematic_ || !in_->sim) {
    // No machine model, or no V4 result to draw it from (V4 failed: anything streamed is
    // dropped): pace the backplot along the work-coordinate path; the machine stays where it is
    // drawn.
    segments_.clear();
    ghosts_.clear();
    toolChanges_.clear();
    motionSegStart_.assign(n + 1, 0);
    if (kinematic_)
      notes_.push_back("the machine simulation (V4) did not run: the machine is not moved in the viewer");
    double t = 0.0;
    for (std::size_t i = 0; i < n; ++i) {
      const sim::Motion& m = motions[i];
      t0_[i] = t;
      if (m.kind != sim::MotionKind::kHome && knownAll(m.from) && knownAll(m.to)) {
        std::vector<Vec3> pts = m.kind == sim::MotionKind::kArc ? arcPoints(m) : std::vector<Vec3>{m.to};
        Vec3 prev = m.from;
        for (const Vec3& p : pts) {
          const SegmentKind k = m.kind == sim::MotionKind::kRapid ? SegmentKind::kRapid : SegmentKind::kFeed;
          t += segmentSeconds({prev.x, prev.y, prev.z}, {p.x, p.y, p.z}, k, m.feed);
          prev = p;
        }
      }
      t1_[i] = t;
    }
    total_ = t;
    return;
  }

  // The machine timeline is V4's own swept paths (MachineSimResult::sweptPaths, or the same paths
  // streamed through addSweptPath), in execution order; nothing here re-derives machine
  // positions. Everything up to the last path was laid out as the paths came; finish the rest.
  stepTimeline(nullptr);
  TimelineState& st = tl_;
  motionSegStart_[n] = static_cast<std::int32_t>(segments_.size());
  motionSegEnd_ = std::move(st.segEnd);
  total_ = st.t;

  if (st.notSimulated)
    notes_.push_back(std::to_string(st.notSimulated) + " motion(s) were not simulated by V4 (see the issues): the machine "
                     "holds its position there in the viewer");
  if (st.fromUnknown)
    notes_.push_back(std::to_string(st.fromUnknown) + " motion(s) start from a position V4 does not know (accepted by "
                     "vertical separation): unknown axes are drawn where the viewer last showed them");
  if (st.outOfOrder)
    notes_.push_back("some machine paths of V4 could not be matched to their motions and are not drawn");
}

// One display segment from the shown position to `to`.
void Scene::pushSegment(const Q& to, SegmentKind k, std::int32_t motion, double feed, std::int32_t change) {
  TimelineState& st = tl_;
  if (to == st.q) return;
  Segment g;
  g.t0 = st.t;
  g.from = st.q;
  g.to = to;
  g.motion = motion;
  g.kind = k;
  g.tool = st.tool;
  g.change = change;
  st.t += segmentSeconds(st.q, to, k, feed);
  g.t1 = st.t;
  segments_.push_back(g);
  st.q = to;
}

// One swept path: the display jumps to its start (V4 knows where the move begins; the display
// may have held an unknown axis), then follows its joints. Where V4 reports an axis as unknown
// (NaN), the display holds the value it last showed (program start: machine home, all joints 0).
void Scene::followPath(const sm::SweptPath& p, std::int32_t motion, double feed, std::int32_t change) {
  TimelineState& st = tl_;
  if (p.joints.empty()) return;
  auto shown = [&](const Vec3& v) {
    Q r = st.q;
    for (int a = 0; a < 3; ++a)
      if (known(comp(v, a))) r[a] = comp(v, a);
    return r;
  };
  auto segmentKind = [](sm::PathKind k) {
    switch (k) {
      case sm::PathKind::kFeed: return SegmentKind::kFeed;
      case sm::PathKind::kArc: return SegmentKind::kArc;
      case sm::PathKind::kRapid: return SegmentKind::kRapid;
      case sm::PathKind::kHome: return SegmentKind::kHome;
      case sm::PathKind::kMachineCoordinates: return SegmentKind::kMachineCoordinates;
      case sm::PathKind::kToolChangeMove: return SegmentKind::kToolChangeMove;
    }
    return SegmentKind::kRapid;
  };
  st.q = shown(p.joints.front());
  const SegmentKind k = segmentKind(p.kind);
  for (std::size_t j = 1; j < p.joints.size(); ++j) pushSegment(shown(p.joints[j]), k, motion, feed, change);
  if (p.fromUnknown) ++st.fromUnknown;
  // Faint ghosts: every other path V4 swept for the same move (dog-leg, Z-first), and the main
  // path of moves the program backplot cannot show (G28, G53, M06 moves).
  const bool hidden = p.kind == sm::PathKind::kHome || p.kind == sm::PathKind::kMachineCoordinates ||
                      p.kind == sm::PathKind::kToolChangeMove;
  if (hidden) ghosts_.push_back({motion, change, p.kind, false, p.tool, p.joints});
  for (const auto& alt : p.alternates) ghosts_.push_back({motion, change, p.kind, true, p.tool, alt});
}

// The machine timeline as a state machine over V4's paths, one at a time (`head`; null: no more
// paths). It walks the motions in order; for each motion first the M06 events before it (the
// tool-change move V4 swept with the old tool when `head` is that move, then the swap), then the
// paths of that motion. Every decision looks only at `head`, so feeding the paths one by one
// gives exactly what walking the whole list would. Returns true when `head` was used (drawn or
// dropped as out of order), false when the walk is done (only with a null head).
bool Scene::stepTimeline(const sm::SweptPath* head) {
  TimelineState& st = tl_;
  const auto& motions = in_->interp->motions;
  const std::size_t n = motions.size();
  for (;;) {
    switch (st.phase) {
      case TimelineState::Phase::kToolChanges: {
        if (st.ci < st.changes.size() && st.changes[st.ci]->motionIndex <= st.motion) {
          // M06 event before motion `st.motion`: the move V4 swept with the old tool (if any),
          // then the swap.
          const sim::InterpEvent& e = *st.changes[st.ci];
          ToolChange c;
          c.nextMotion = static_cast<std::int32_t>(st.motion);
          c.tool = e.tool;
          c.previousTool = st.tool;
          c.program = e.program;
          c.line = e.line;
          c.time = st.t;
          toolChanges_.push_back(c);
          const auto change = static_cast<std::int32_t>(toolChanges_.size() - 1);
          bool used = false;
          if (head && head->kind == sm::PathKind::kToolChangeMove &&
              head->motionIndex == static_cast<long long>(st.motion)) {
            followPath(*head, -1, 0.0, change);
            used = true;
          }
          st.tool = e.tool;
          Segment g;
          g.t0 = st.t;
          g.from = g.to = st.q;
          g.kind = SegmentKind::kToolSwap;
          g.tool = st.tool;
          g.change = change;
          st.t += in_->timing.toolChangeSeconds;
          g.t1 = st.t;
          segments_.push_back(g);
          ++st.ci;
          if (used) return true;
          continue;
        }
        if (st.motion >= n) {
          st.phase = TimelineState::Phase::kDone;
          continue;
        }
        t0_[st.motion] = st.t;
        motionSegStart_[st.motion] = static_cast<std::int32_t>(segments_.size());
        st.drawn = false;
        st.phase = TimelineState::Phase::kSkip;
        continue;
      }
      case TimelineState::Phase::kSkip:
        // Paths of earlier motions left over (should not happen: V4 records in execution order).
        if (head && head->motionIndex < static_cast<long long>(st.motion)) {
          st.outOfOrder = true;
          return true;
        }
        st.phase = TimelineState::Phase::kDraw;
        continue;
      case TimelineState::Phase::kDraw: {
        if (head && head->motionIndex == static_cast<long long>(st.motion) &&
            head->kind != sm::PathKind::kToolChangeMove) {
          if (head->tool != st.tool) st.tool = head->tool;
          followPath(*head, static_cast<std::int32_t>(st.motion), motions[st.motion].feed, -1);
          st.drawn = true;
          return true;
        }
        if (!st.drawn) ++st.notSimulated;
        t1_[st.motion] = st.t;
        st.segEnd[st.motion] = static_cast<std::int32_t>(segments_.size());
        ++st.motion;
        st.phase = TimelineState::Phase::kToolChanges;
        continue;
      }
      case TimelineState::Phase::kDone:
        if (head) {
          st.outOfOrder = true;
          return true;
        }
        return false;
    }
  }
}

// Maps the paced timeline onto the V8 estimate (hsim_scene.h, "Timing"). Display only.
void Scene::applyEstimate() {
  const CycleTimeRun* c = in_->cycle;
  if (!c || !c->available) return;
  const auto& em = c->estimate.motions;
  const std::size_t n = t0_.size();
  if (em.size() != n) {
    notes_.push_back("the cycle-time estimate does not match the motions: playback uses display pacing");
    return;
  }
  std::vector<double> nt0(n), nt1(n);
  for (std::size_t i = 0; i < n; ++i) {
    nt0[i] = em[i].start;
    nt1[i] = em[i].start + std::max(0.0, em[i].duration);
  }
  // V8's tool-change interval before each motion (the first one when there are several).
  std::map<std::size_t, std::pair<double, double>> changeAt;
  for (const auto& e : c->estimate.events)
    if (e.kind == sim::cycle_time::EventKind::kToolChange)
      changeAt.emplace(e.beforeMotion, std::make_pair(e.start, e.start + std::max(0.0, e.duration)));
  const double v8Total = c->estimate.totalSeconds;
  auto gapInterval = [&](std::size_t g) {
    if (auto it = changeAt.find(g); it != changeAt.end()) return it->second;
    const double a = g > 0 && g <= n ? nt1[g - 1] : 0.0;
    const double b = g < n ? nt0[g] : std::max(v8Total, a);
    return std::make_pair(a, std::max(a, b));
  };
  // Runs of consecutive segments with one owner: a motion, or the M06 segments before a motion.
  auto gapOf = [&](const Segment& g) -> std::int64_t {
    if (g.change < 0 || static_cast<std::size_t>(g.change) >= toolChanges_.size()) return -1;
    return toolChanges_[static_cast<std::size_t>(g.change)].nextMotion;
  };
  double last = 0.0;
  std::size_t k = 0;
  while (k < segments_.size()) {
    const Segment& first = segments_[k];
    const std::int64_t gap = first.motion < 0 ? gapOf(first) : -1;
    std::size_t e = k + 1;
    while (e < segments_.size() &&
           (first.motion >= 0 ? segments_[e].motion == first.motion
                              : segments_[e].motion < 0 && gapOf(segments_[e]) == gap))
      ++e;
    double lo = last, hi = last;
    if (first.motion >= 0 && static_cast<std::size_t>(first.motion) < n) {
      lo = nt0[static_cast<std::size_t>(first.motion)];
      hi = nt1[static_cast<std::size_t>(first.motion)];
    } else if (gap >= 0) {
      std::tie(lo, hi) = gapInterval(static_cast<std::size_t>(gap));
    }
    lo = std::max(lo, last);   // never run backwards (display)
    hi = std::max(hi, lo);
    const double a = segments_[k].t0, b = segments_[e - 1].t1;
    const double count = static_cast<double>(e - k);
    for (std::size_t j = k; j < e; ++j) {
      Segment& g = segments_[j];
      if (b > a) {
        g.t0 = lo + (g.t0 - a) / (b - a) * (hi - lo);
        g.t1 = lo + (g.t1 - a) / (b - a) * (hi - lo);
      } else {
        g.t0 = lo + static_cast<double>(j - k) / count * (hi - lo);
        g.t1 = lo + static_cast<double>(j - k + 1) / count * (hi - lo);
      }
    }
    last = hi;
    k = e;
  }
  for (ToolChange& tc : toolChanges_) tc.time = std::numeric_limits<double>::infinity();
  for (const Segment& g : segments_)
    if (g.change >= 0 && static_cast<std::size_t>(g.change) < toolChanges_.size())
      toolChanges_[static_cast<std::size_t>(g.change)].time =
          std::min(toolChanges_[static_cast<std::size_t>(g.change)].time, g.t0);
  for (ToolChange& tc : toolChanges_)
    if (!std::isfinite(tc.time)) tc.time = gapInterval(static_cast<std::size_t>(std::max(0, tc.nextMotion))).first;
  t0_ = std::move(nt0);
  t1_ = std::move(nt1);
  total_ = std::max({v8Total, last, n ? t1_[n - 1] : 0.0});
  v8Timing_ = true;
}

void Scene::buildStock() {
  const Box3 box = in_->setup->job.stock;
  const double area = (box.max.x - box.min.x) * (box.max.y - box.min.y);
  stockResolution_ = std::max(kMinStockResolution, std::sqrt(std::max(area, 0.0) / kStockCellBudget));
  stock::HeightMapStock hm(stockResolution_);
  auto base = hm.createBox(box);
  if (!base.ok()) {
    notes_.push_back("stock: " + base.error().message);
    return;
  }
  SnapshotId cur = base.value();
  const std::size_t batch = std::max<std::size_t>(2000, segments_.size() / 40);
  const int swaps = static_cast<int>(std::count_if(segments_.begin(), segments_.end(),
                                                   [](const Segment& g) { return g.kind == SegmentKind::kToolSwap; }));
  const int stride = std::max(1, (swaps + kMaxStockSnapshots - 1) / kMaxStockSnapshots);
  Toolpath tp;
  bool open = false, removedSince = false, failed = false;
  int curTool = -1, swapIndex = 0;
  std::size_t inBatch = 0;
  Vec3 last;
  long long through = -1;

  auto flush = [&]() {
    if (open && !tp.moves.empty() && !failed) {
      auto it = in_->assemblies->find(curTool);
      auto res = hm.remove(cur, tp, it->second);
      if (res.ok()) {
        cur = res.value().snapshot;
        removedSince = true;
      } else {
        failed = true;
        notes_.push_back("stock display stopped: " + res.error().message);
      }
    }
    open = false;
    inBatch = 0;
    tp = Toolpath{};
  };
  auto snapshot = [&](double time, const std::string& reason) {
    if (failed || !removedSince) return;
    auto grid = sm::readHeightGrid(hm, cur, box);
    if (!grid.ok()) {
      failed = true;
      notes_.push_back("stock display stopped: " + grid.error().message);
      return;
    }
    auto mesh = sm::heightGridMesh(grid.value());
    stock_.push_back({through, time, reason, mesh.ok() ? mesh.value() : Mesh{}});
    removedSince = false;
  };
  const Vec3 origin = setupOrigin_;
  const std::size_t reportEvery = std::max<std::size_t>(1, segments_.size() / 50);
  std::size_t index = 0;
  for (const Segment& g : segments_) {
    if (in_->progress && index++ % reportEvery == 0)
      in_->progress(static_cast<double>(index) / static_cast<double>(segments_.size()));
    if (g.kind == SegmentKind::kToolSwap) {
      flush();
      if (swapIndex++ % stride == stride - 1 || stride == 1) snapshot(g.t0, "tool change");
      continue;
    }
    if (g.motion >= 0) through = g.motion;
    auto it = in_->assemblies->find(g.tool);
    if (g.tool == 0 || it == in_->assemblies->end()) {
      flush();
      continue;
    }
    const double gauge = it->second.gaugeLength;
    const Vec3 a = tipInWorkpiece(g.from, gauge) - origin;
    const Vec3 b = tipInWorkpiece(g.to, gauge) - origin;
    if (open && (g.tool != curTool || distance(last, a) > 1e-9 || inBatch >= batch)) flush();
    if (!open) {
      tp.start = a;
      curTool = g.tool;
      open = true;
    }
    const bool rapid = g.kind == SegmentKind::kRapid || g.kind == SegmentKind::kHome ||
                       g.kind == SegmentKind::kToolChangeMove;
    tp.moves.push_back(LinearMove{b, 0.0, rapid ? MoveType::kRapid : MoveType::kCutting});
    last = b;
    ++inBatch;
  }
  flush();
  snapshot(total_, "end of program");
}

IssuePlace Scene::place(const sm::Issue& issue) const {
  IssuePlace p;
  const std::size_t n = t0_.size();
  if (issue.motionIndex < 0 || !in_->interp) return p;
  if (static_cast<std::size_t>(issue.motionIndex) >= n) {
    p.time = total_;
    return p;
  }
  const auto mi = static_cast<std::size_t>(issue.motionIndex);
  p.time = t0_[mi];
  if (!kinematic_ || motionSegEnd_.size() != n) return p;
  // Segments of the motion, and of any M06 move just before it.
  const std::size_t lo = mi > 0 ? static_cast<std::size_t>(motionSegEnd_[mi - 1]) : 0;
  const std::size_t hi = static_cast<std::size_t>(motionSegEnd_[mi]);
  Q q{kNaN, kNaN, kNaN};
  for (const auto& ax : issue.axes)
    for (int a = 0; a < 3; ++a)
      if (ax.address == kAxis[a]) q[a] = ax.value;
  int tool = issue.tool;
  Q shown{kNaN, kNaN, kNaN};
  if (known(q[0]) && known(q[1]) && known(q[2])) {
    // The machine position of the event: the nearest point of the motion's path.
    double best = std::numeric_limits<double>::infinity();
    for (std::size_t k = lo; k < hi && k < segments_.size(); ++k) {
      const Segment& g = segments_[k];
      const Vec3 a = vecOf(g.from), b = vecOf(g.to), x = vecOf(q);
      const Vec3 d = b - a;
      const double dd = dot(d, d);
      const double s = dd > 0 ? std::clamp(dot(x - a, d) / dd, 0.0, 1.0) : 0.0;
      const double dist = distance(a + d * s, x);
      if (dist < best) {
        best = dist;
        p.time = g.t0 + s * (g.t1 - g.t0);
        if (tool == 0) tool = g.tool;
      }
    }
    shown = q;
  } else {
    // Machine position not known to the simulation: where the display stands at the motion start.
    const std::size_t first = static_cast<std::size_t>(motionSegStart_[mi]);
    if (first < hi && first < segments_.size()) {
      shown = segments_[first].from;
      if (tool == 0) tool = segments_[first].tool;
    } else if (first > 0 && first <= segments_.size()) {
      shown = segments_[first - 1].to;
      if (tool == 0) tool = segments_[first - 1].tool;
    } else {
      shown = {0, 0, 0};
    }
  }
  // V4's contact point (closest point on the body that was hit), moved from the machine frame
  // at the contact pose into the workpiece link's home frame. Otherwise the tool tip.
  if (issue.hasContactPoint && known(q[0]) && known(q[1]) && known(q[2]) && knownAll(issue.contactMachine)) {
    const Frame wpInv = sm::inverse(poses(q)[static_cast<std::size_t>(wp_)]);
    p.point = wpInv.toParent(issue.contactMachine);
    if (knownAll(issue.movingPointMachine)) p.movingPoint = wpInv.toParent(issue.movingPointMachine);
    p.atContact = true;
  } else {
    p.point = tipInWorkpiece(shown, gaugeOf(tool));
  }
  p.pointWcs = *p.point - setupOrigin_;
  return p;
}

std::string Scene::write(BlobWriter& blob) const {
  const su::Setup& setup = *in_->setup;
  const su::JobFile& job = setup.job;
  const MachineDefinition& md = setup.machine.machine;
  std::string o;

  // Work offsets (index list for motion/wcs).
  std::vector<std::string> wcsNames;
  for (const su::WorkOffset& w : job.workOffsets) wcsNames.push_back(w.code);

  // Motions.
  if (in_->interp) {
    const auto& motions = in_->interp->motions;
    const std::size_t n = motions.size();
    std::vector<std::uint8_t> kind(n), flags(n), plane(n);
    std::vector<std::int32_t> line(n), program(n), tool(n), wcs(n), hRegister(n);
    std::vector<float> feed(n), rpm(n), from(3 * n), to(3 * n), center(3 * n), machineTo(3 * n), localShift(3 * n);
    for (std::size_t i = 0; i < n; ++i) {
      const sim::Motion& m = motions[i];
      kind[i] = static_cast<std::uint8_t>(m.kind == sim::MotionKind::kRapid    ? 0
                                          : m.kind == sim::MotionKind::kLinear ? 1
                                          : m.kind == sim::MotionKind::kArc    ? 2
                                                                               : 3);
      flags[i] = static_cast<std::uint8_t>((m.ccw ? 1 : 0) | (m.fromCycle ? 2 : 0) | (m.cutterComp ? 4 : 0) |
                                           (m.spindleOn ? 8 : 0) | (m.machineCoords ? 16 : 0) |
                                           (m.lengthComp ? 32 : 0));
      hRegister[i] = m.lengthComp ? m.hRegister : -1;
      plane[i] = static_cast<std::uint8_t>(m.plane == Plane::kXY ? 0 : m.plane == Plane::kXZ ? 1 : 2);
      line[i] = m.line;
      auto pi = std::find(in_->programs.begin(), in_->programs.end(),
                          m.program == in_->interpOptions->mainProgramName ? std::string() : m.program);
      program[i] = pi == in_->programs.end() ? -1 : static_cast<std::int32_t>(pi - in_->programs.begin());
      tool[i] = m.tool;
      auto wi = std::find(wcsNames.begin(), wcsNames.end(), m.wcs);
      if (wi == wcsNames.end()) {
        wcsNames.push_back(m.wcs);
        wi = wcsNames.end() - 1;
      }
      wcs[i] = static_cast<std::int32_t>(wi - wcsNames.begin());
      feed[i] = static_cast<float>(m.feed);
      rpm[i] = static_cast<float>(m.spindleRpm);
      const bool arc = m.kind == sim::MotionKind::kArc;
      for (int a = 0; a < 3; ++a) {
        from[3 * i + a] = static_cast<float>(comp(m.from, a));
        to[3 * i + a] = static_cast<float>(comp(m.to, a));
        center[3 * i + a] = arc ? static_cast<float>(comp(m.center, a)) : std::numeric_limits<float>::quiet_NaN();
        machineTo[3 * i + a] = m.machineCoords ? static_cast<float>(comp(m.machineTo, a))
                                               : std::numeric_limits<float>::quiet_NaN();
        localShift[3 * i + a] = static_cast<float>(comp(m.localShift, a));
      }
    }
    blob.addU8("motion/kind", kind);
    blob.addU8("motion/flags", flags);
    blob.addU8("motion/plane", plane);
    blob.addI32("motion/line", line);
    blob.addI32("motion/program", program);
    blob.addI32("motion/tool", tool);
    blob.addI32("motion/wcs", wcs);
    blob.addF32("motion/feed", feed);
    blob.addF32("motion/rpm", rpm);
    blob.addF32("motion/from", from);
    blob.addF32("motion/to", to);
    blob.addF32("motion/center", center);
    blob.addF64("motion/t0", t0_);
    blob.addF64("motion/t1", t1_);
    blob.addF32("motion/machineTo", machineTo);
    blob.addF32("motion/localShift", localShift);
    blob.addI32("motion/hRegister", hRegister);
  }

  // Machine paths V4 swept that the program backplot cannot show (G28, G53, M06 moves) and the
  // alternates (dog-leg rapids, G28 Z-first): tool tip of the tool in the spindle, workpiece-link
  // home frame, sorted by the time they become relevant (playback draws a prefix).
  {
    struct GhostSeg {
      double t0;
      std::size_t order;
      Vec3 a, b;
      std::int32_t motion;
      std::uint8_t kind;
    };
    std::vector<GhostSeg> segs;
    for (const Ghost& gh : ghosts_) {
      double when = 0.0;
      if (gh.motion >= 0 && static_cast<std::size_t>(gh.motion) < t0_.size()) when = t0_[static_cast<std::size_t>(gh.motion)];
      else if (gh.change >= 0 && static_cast<std::size_t>(gh.change) < toolChanges_.size())
        when = toolChanges_[static_cast<std::size_t>(gh.change)].time;
      const std::uint8_t kind = gh.alternate ? 3
                                : gh.kind == sm::PathKind::kHome ? 0
                                : gh.kind == sm::PathKind::kMachineCoordinates ? 1
                                                                                 : 2;
      const double gauge = gaugeOf(gh.tool);
      for (std::size_t j = 1; j < gh.joints.size(); ++j) {
        const Vec3 qa = gh.joints[j - 1], qb = gh.joints[j];
        if (!knownAll(qa) || !knownAll(qb) || qa == qb) continue;
        segs.push_back({when, segs.size(), tipInWorkpiece({qa.x, qa.y, qa.z}, gauge),
                        tipInWorkpiece({qb.x, qb.y, qb.z}, gauge), gh.motion, kind});
      }
    }
    std::stable_sort(segs.begin(), segs.end(), [](const GhostSeg& x, const GhostSeg& y) { return x.t0 < y.t0; });
    std::vector<float> pos;
    std::vector<double> gt0;
    std::vector<std::int32_t> gm;
    std::vector<std::uint8_t> gk;
    pos.reserve(segs.size() * 6);
    for (const GhostSeg& g : segs) {
      for (const Vec3& v : {g.a, g.b}) {
        pos.push_back(static_cast<float>(v.x));
        pos.push_back(static_cast<float>(v.y));
        pos.push_back(static_cast<float>(v.z));
      }
      gt0.push_back(g.t0);
      gm.push_back(g.motion);
      gk.push_back(g.kind);
    }
    blob.addF32("machinePath/positions", pos);
    blob.addF64("machinePath/t0", gt0);
    blob.addI32("machinePath/motion", gm);
    blob.addU8("machinePath/kind", gk);
  }

  // Machine timeline.
  {
    const std::size_t m = segments_.size();
    std::vector<double> t0(m), t1(m);
    std::vector<float> from(3 * m), to(3 * m);
    std::vector<std::int32_t> motion(m), tool(m);
    std::vector<std::uint8_t> kind(m);
    for (std::size_t i = 0; i < m; ++i) {
      const Segment& g = segments_[i];
      t0[i] = g.t0;
      t1[i] = g.t1;
      for (int a = 0; a < 3; ++a) {
        from[3 * i + a] = static_cast<float>(g.from[a]);
        to[3 * i + a] = static_cast<float>(g.to[a]);
      }
      motion[i] = g.motion;
      tool[i] = g.tool;
      kind[i] = static_cast<std::uint8_t>(g.kind);
    }
    blob.addF64("timeline/t0", t0);
    blob.addF64("timeline/t1", t1);
    blob.addF32("timeline/from", from);
    blob.addF32("timeline/to", to);
    blob.addI32("timeline/motion", motion);
    blob.addI32("timeline/tool", tool);
    blob.addU8("timeline/kind", kind);
  }

  // Machine description.
  o += ",\"machine\":{\"drawn\":";
  o += kinematic_ ? "true" : "false";
  o += ",\"links\":[";
  for (std::size_t i = 0; i < links_.size(); ++i) {
    const Link& l = links_[i];
    if (i) o += ',';
    o += "{\"name\":";
    str(o, l.name);
    o += ",\"parent\":";
    str(o, l.parent);
    o += ",\"address\":";
    str(o, l.address);
    o += ",\"type\":";
    str(o, su::jointTypeName(l.joint.type));
    o += ",\"axis\":";
    vec(o, l.joint.axis);
    o += ",\"min\":";
    num(o, l.joint.min);
    o += ",\"max\":";
    num(o, l.joint.max);
    o += ",\"rapidRate\":";
    num(o, l.joint.rapidRate);
    o += ",\"maxFeed\":";
    num(o, l.joint.maxFeed);
    o += '}';
  }
  o += "],\"spindle\":{\"link\":";
  str(o, md.spindle.link);
  o += ",\"gaugePoint\":";
  vec(o, md.spindle.gaugePoint);
  o += ",\"toolDirection\":";
  vec(o, md.spindle.toolDirection);
  o += "},\"workpieceLink\":";
  str(o, md.workpieceLink);
  o += ",\"toolChangePosition\":";
  if (md.toolChangePosition) vec(o, *md.toolChangePosition); else o += "null";
  o += ",\"setupOrigin\":";
  vec(o, setupOrigin_);
  o += ",\"workOffsets\":[";
  for (std::size_t k = 0; k < wcsNames.size(); ++k) {
    if (k) o += ',';
    o += "{\"code\":";
    str(o, wcsNames[k]);
    const su::WorkOffset* w = su::findWorkOffset(job, wcsNames[k]);
    o += ",\"value\":";
    if (w) vec(o, w->value); else o += "null";
    o += ",\"partZero\":";
    auto pz = partZero_.find(wcsNames[k]);
    if (pz != partZero_.end()) vec(o, pz->second); else o += "null";
    o += '}';
  }
  o += "]}";

  // Bodies: machine bodies, fixtures.
  o += ",\"bodies\":[";
  bool first = true;
  int meshIndex = 0;
  auto body = [&](const std::string& name, const char* kind, const std::string& subKind, const std::string& link,
                  const Mesh& mesh, Vec3 offset) {
    const std::string prefix = "body/" + std::to_string(meshIndex++);
    blob.addMesh(prefix, mesh, offset);
    if (!first) o += ',';
    first = false;
    o += "{\"name\":";
    str(o, name);
    o += ",\"kind\":\"";
    o += kind;
    o += "\",\"subKind\":";
    str(o, subKind);
    o += ",\"link\":";
    str(o, link);
    o += ",\"mesh\":";
    str(o, prefix);
    o += '}';
  };
  for (const MachineBody& b : md.bodies) {
    if (b.mesh.indices.empty()) continue;   // STL not loaded (reported as an issue)
    body(b.name, b.link == md.spindle.link ? "spindle" : "machine", "", b.link, transformed(b.mesh, b.placement), {});
  }
  if (kinematic_) {
    for (const su::FixtureSpec& f : job.fixtures) {
      auto mesh = su::tessellate(f.shape);
      if (mesh.ok()) body(f.name, "fixture", su::fixtureKindName(f.kind), md.workpieceLink, mesh.value(), setupOrigin_);
    }
  }
  o += ']';

  // Tools.
  o += ",\"tools\":[";
  first = true;
  if (in_->assemblies && kinematic_) {
    for (const auto& [number, a] : *in_->assemblies) {
      if (!first) o += ',';
      first = false;
      o += "{\"number\":" + std::to_string(number) + ",\"description\":";
      const Tool* t = su::findTool(job, number);
      str(o, t ? t->description : "");
      o += ",\"lengthOffset\":" + std::to_string(t ? t->lengthOffset : 0);
      o += ",\"diameter\":";
      num(o, a.cutter.diameter);
      o += ",\"fluteLength\":";
      num(o, a.cutter.fluteLength);
      o += ",\"stickOut\":";
      num(o, a.stickOut);
      o += ",\"gaugeLength\":";
      num(o, a.gaugeLength);
      o += ",\"parts\":[";
      auto prof = sm::toolProfiles(a);
      if (prof.ok()) {
        const Frame tl = toolLocal(a.gaugeLength);
        bool firstPart = true;
        auto part = [&](const char* name, const std::vector<Vec2>& profile) {
          auto mesh = adapters::tessellateRevolved(profile, kRevolvedOversize);
          if (!mesh.ok()) return;
          const std::string prefix = "tool/" + std::to_string(number) + "/" + name;
          blob.addMesh(prefix, transformed(mesh.value(), tl));
          if (!firstPart) o += ',';
          firstPart = false;
          o += "{\"part\":\"";
          o += name;
          o += "\",\"mesh\":";
          str(o, prefix);
          o += '}';
        };
        part("flutes", prof.value().flutes);
        if (prof.value().shank) part("shank", *prof.value().shank);
        part("holder", prof.value().holder);
      }
      o += "]";
      if (!prof.ok()) {
        o += ",\"error\":";
        str(o, prof.error().message);
      }
      o += '}';
    }
  }
  o += ']';

  // Tool changes.
  o += ",\"toolChanges\":[";
  for (std::size_t k = 0; k < toolChanges_.size(); ++k) {
    const ToolChange& c = toolChanges_[k];
    if (k) o += ',';
    o += "{\"time\":";
    num(o, c.time);
    o += ",\"nextMotion\":" + std::to_string(c.nextMotion) + ",\"tool\":" + std::to_string(c.tool) +
         ",\"previousTool\":" + std::to_string(c.previousTool) + ",\"program\":";
    str(o, c.program == in_->interpOptions->mainProgramName ? std::string() : c.program);
    o += ",\"line\":" + std::to_string(c.line) + '}';
  }
  o += ']';

  // Timing.
  o += ",\"timing\":{\"model\":";
  str(o, v8Timing_ ? "V8 cycle-time estimate (see cycleTime): motion start and duration; the machine timeline is "
                     "spread within each motion and the M06 moves within V8's tool-change time"
                   : "display pacing: feed moves at the programmed feed, rapids at each axis's rapid rate, a fixed "
                     "tool-change time; the V8 cycle-time estimate is not available (see cycleTime)");
  o += ",\"v8\":";
  o += v8Timing_ ? "true" : "false";
  o += ",\"totalSeconds\":";
  num(o, total_);
  {
    const auto* cs = in_->cycleSetup;
    const bool stub = !(cs && cs->model.toolChangeSeconds);
    const double tc = v8Timing_ ? (stub ? sim::cycle_time::kDefaultToolChangeSeconds : *cs->model.toolChangeSeconds)
                                : in_->timing.toolChangeSeconds;
    o += ",\"toolChangeSeconds\":";
    num(o, tc);
    o += ",\"toolChangeSecondsIsPlaceholder\":";
    o += (stub || !v8Timing_) ? "true" : "false";
  }
  o += ",\"fallbackRapid\":";
  num(o, in_->timing.fallbackRapid);
  o += '}';

  // Stock snapshots (setup work coordinates + setupOrigin = workpiece-link home frame).
  o += ",\"stockResolution\":";
  num(o, stockResolution_);
  o += ",\"stockSnapshots\":[";
  for (std::size_t k = 0; k < stock_.size(); ++k) {
    const StockSnapshot& sn = stock_[k];
    const std::string prefix = "stock/" + std::to_string(k);
    blob.addMesh(prefix, sn.mesh, setupOrigin_);
    if (k) o += ',';
    o += "{\"throughMotion\":" + std::to_string(sn.throughMotion) + ",\"time\":";
    num(o, sn.time);
    o += ",\"reason\":";
    str(o, sn.reason);
    o += ",\"link\":";
    str(o, md.workpieceLink);
    o += ",\"mesh\":";
    str(o, prefix);
    o += '}';
  }
  o += ']';

  // Offset changes made by the program (G10, G52, G92), for the program view and the readout.
  o += ",\"offsetChanges\":[";
  if (in_->interp) {
    const auto& changes = in_->interp->offsetChanges;
    for (std::size_t k = 0; k < changes.size(); ++k) {
      const sim::OffsetChange& c = changes[k];
      if (k) o += ',';
      o += "{\"kind\":";
      str(o, offsetChangeKindName(c.kind));
      o += ",\"program\":";
      str(o, c.program == in_->interpOptions->mainProgramName ? std::string() : c.program);
      o += ",\"line\":" + std::to_string(c.line) + ",\"target\":";
      str(o, c.target);
      o += ",\"incremental\":";
      o += c.incremental ? "true" : "false";
      o += ",\"xyz\":";
      vec(o, c.xyz);
      o += ",\"value\":";
      num(o, c.value);
      o += ",\"motionIndex\":" + std::to_string(c.motionIndex) + '}';
    }
  }
  o += ']';

  o += ",\"displayNotes\":[";
  for (std::size_t k = 0; k < notes_.size(); ++k) {
    if (k) o += ',';
    str(o, notes_[k]);
  }
  o += ']';
  return o;
}

}  // namespace cam::hsim
