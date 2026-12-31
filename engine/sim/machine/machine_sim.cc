// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
#include "engine/sim/machine/machine_sim.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <limits>
#include <map>
#include <optional>
#include <set>
#include <tuple>
#include <utility>

#include "engine/sim/machine/det_trig.h"
#include "engine/sim/machine/height_bound.h"
#include "engine/sim/machine/heightmap_mesh.h"
#include "engine/sim/machine/line_words.h"
#include "engine/sim/machine/kinematics.h"
#include "engine/sim/machine/rotary_motion.h"
#include "engine/sim/machine/rotary_replay.h"
#include "engine/sim/machine/tool_bodies.h"
#include "engine/sim/machine/tool_changer.h"
#include "engine/sim/setup/v3_dialect.h"
#include "engine/stock/heightmap/heightmap_stock.h"
#include "engine/types/units.h"

namespace cam::sim::machine {
namespace {

constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();
constexpr double kSyncTol = 1e-6;     // interpreter position vs machine position, mm
constexpr double kLimitTol = 1e-9;    // axis travel, mm
constexpr int kToolGroup = 1 << 20;   // CollisionWorld group of the tool assembly
// Level-1 contact test (provablyFar): margin added to every clearance, covering the collision
// world's enlargement of revolved solids and rounding; and the longest piece a diagonal move
// is split into.
constexpr double kLevel1Margin = 0.1;        // mm
constexpr double kLevel1PieceLength = 2.0;   // mm
// Tool changer (machine_sim.h "Tool changer"): with the carousel underside a placeholder, the
// changer is assumed to reach no lower than this far below the tip of the longest tool hanging in
// it; and the envelope's top above the tool-change gauge line (nothing on the table reaches it).
constexpr double kUnknownChangerMargin = 50.0;    // mm
constexpr double kChangerEnvelopeAbove = 1000.0;  // mm
const char* const kAxisName[3] = {"X", "Y", "Z"};

using Q = std::array<double, 3>;      // machine X, Y, Z (NaN: unknown)

// A block that switches tool length compensation (the dialect's length.positive or length.cancel).
bool isLengthBlock(const BlockWords& b) { return b.has("length.positive") || b.has("length.cancel"); }

bool known(double v) { return !std::isnan(v); }
bool allKnown(const Q& q) { return known(q[0]) && known(q[1]) && known(q[2]); }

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

double comp(Vec3 v, int a) { return a == 0 ? v.x : a == 1 ? v.y : v.z; }

Mesh boxMesh(Vec3 lo, Vec3 hi) {
  setup::Shape s;
  s.kind = setup::ShapeKind::kBox;
  s.box = Box3{lo, hi};
  return setup::tessellate(s).value();
}

// ---------------------------------------------------------------------------------------------
// Stock: V2 height map cut by the simulation; each snapshot is released once replaced.

struct StockSeg {
  Vec3 a, b;            // tool tip, setup frame
  bool rapid = false;
  long long motion = 0;
  stock::HeightMapStock::Deviation dev;  // real tip within this of the segment (arc chords)
};

struct V2Finding {
  StockIssue::Kind kind;
  long long motion;
};

class StockTracker {
 public:
  StockTracker(const Box3& box, double resolution) : box_(box), resolution_(resolution) {}

  Status init() {
    stock_ = std::make_unique<stock::HeightMapStock>(resolution_);
    auto id = stock_->createBox(box_);
    if (!id.ok()) return id.error();
    current_ = id.value();
    return Status::Ok();
  }

  // `dev`: how far the real tool tip can be from each segment (arc chords: arcChords()'s
  // stockDev; zero for straight moves). The height map cuts only what every such position cuts
  // and checks what any of them could hit (HeightMapStock::removeWithin).
  void add(long long motion, int tool, const ToolAssembly& assembly, const std::vector<std::pair<Vec3, Vec3>>& segs,
           bool rapid, stock::HeightMapStock::Deviation dev = {}) {
    for (const auto& [a, b] : segs) {
      if (runs_.empty() || runs_.back().tool != tool || distance(runs_.back().segs.back().b, a) > 1e-9)
        runs_.push_back(Run{tool, assembly, {}});
      runs_.back().segs.push_back({a, b, rapid, motion, dev});
    }
    lastAdded_ = std::max(lastAdded_, motion);
  }

  bool pending() const { return !runs_.empty(); }
  // True when material may have been removed since the exported mesh.
  bool meshStale() const { return pending() || committedThrough_ != meshThrough_; }
  long long committedThrough() const { return committedThrough_; }
  long long meshThrough() const { return meshThrough_; }
  int meshIndex() const { return meshIndex_; }

  Status commit(std::vector<V2Finding>& findings) {
    for (const Run& r : runs_) {
      Toolpath tp;
      tp.start = r.segs.front().a;
      std::vector<stock::HeightMapStock::Deviation> dev;
      for (const auto& s : r.segs) {
        tp.moves.push_back(LinearMove{s.b, 0.0, s.rapid ? MoveType::kRapid : MoveType::kCutting});
        dev.push_back(s.dev);
      }
      auto res = stock_->removeWithin(current_, tp, r.assembly, dev);
      if (!res.ok()) return res.error();
      for (const auto& is : res.value().issues)
        if (is.moveIndex < r.segs.size()) findings.push_back({is.kind, r.segs[is.moveIndex].motion});
      if (auto st = advance(res.value().snapshot); !st.ok()) return st;
    }
    runs_.clear();
    committedThrough_ = std::max(committedThrough_, lastAdded_);
    return Status::Ok();
  }

  // Removes the tool's sweep along `segs` from the committed stock now, without findings and
  // without advancing committedThrough() (the motion is committed again later; removal is
  // idempotent). Used for the part of the current motion already cut. Requires !pending().
  Status removeNow(const ToolAssembly& assembly, const std::vector<std::pair<Vec3, Vec3>>& segs,
                   stock::HeightMapStock::Deviation dev = {}) {
    if (pending()) return makeError(ErrorCode::kInternal, "stock: removeNow with pending motions");
    if (segs.empty()) return Status::Ok();
    Toolpath tp;
    tp.start = segs.front().first;
    Vec3 at = tp.start;
    for (const auto& [a, b] : segs) {
      if (distance(at, a) > 1e-9) tp.moves.push_back(LinearMove{a, 0.0, MoveType::kCutting});
      tp.moves.push_back(LinearMove{b, 0.0, MoveType::kCutting});
      at = b;
    }
    auto res = stock_->removeWithin(current_, tp, assembly,
                                    std::vector<stock::HeightMapStock::Deviation>(tp.moves.size(), dev));
    if (!res.ok()) return res.error();
    return advance(res.value().snapshot);
  }

  Result<HeightGrid> grid() const { return readHeightGrid(*stock_, current_, box_); }

  // Mesh of the committed stock; marks it as the exported state. meshBound() then bounds the
  // heights of exactly this mesh (level 1, see "Performance").
  Result<Mesh> exportMesh(double& volume) {
    auto g = grid();
    if (!g.ok()) return g.error();
    volume = materialVolume(g.value());
    meshVolume_ = volume;
    meshThrough_ = committedThrough_;
    ++meshIndex_;
    meshBound_ = HeightBound(g.value());
    auto mesh = heightGridMesh(g.value());
    exported_ = mesh.ok();
    exportedSnapshot_ = current_;
    return mesh;
  }
  // True when the last exportMesh() gave a mesh and the height map has not changed since (the
  // same snapshot: remove() and removeNow() always make a new one). exportMesh() would then
  // return the same mesh, bit for bit: heightGridMesh() is a function of the grid alone.
  bool unchangedSinceExport() const { return exported_ && exportedSnapshot_.value == current_.value; }
  // What exportMesh() does besides making the mesh, for a refresh with unchangedSinceExport():
  // the next mesh index, the committed motion, and the volume (that of the same grid).
  double reexport() {
    meshThrough_ = committedThrough_;
    ++meshIndex_;
    return meshVolume_;
  }
  double meshVolume() const { return meshVolume_; }
  // Volume of the uncut stock, which is the stock body the worlds start with; its heights are
  // those of the initial grid.
  Result<double> initialVolume() {
    auto g = grid();
    if (!g.ok()) return g.error();
    meshVolume_ = materialVolume(g.value());
    meshBound_ = HeightBound(g.value());
    return meshVolume_;
  }
  const HeightBound& meshBound() const { return meshBound_; }

  Result<double> volume() const {
    auto g = grid();
    if (!g.ok()) return g.error();
    return materialVolume(g.value());
  }

  Result<bool> isClear(Vec3 a, Vec3 b, const ToolAssembly& tool) const { return stock_->isClear(current_, a, b, tool); }

 private:
  struct Run {
    int tool;
    ToolAssembly assembly;
    std::vector<StockSeg> segs;
  };

  // The new snapshot replaces the current one, which nothing reads again: free it, so the
  // height map holds one snapshot however long the program is (SimOptions::maxStockSnapshots
  // is therefore never reached).
  Status advance(SnapshotId next) {
    const SnapshotId old = current_;
    current_ = next;
    return stock_->release(old);
  }

  Box3 box_;
  double resolution_;
  std::unique_ptr<stock::HeightMapStock> stock_;
  SnapshotId current_;
  std::vector<Run> runs_;
  long long lastAdded_ = -1, committedThrough_ = -1, meshThrough_ = -1;
  int meshIndex_ = 0;
  double meshVolume_ = 0.0;
  HeightBound meshBound_;       // heights of the stock geometry in the collision worlds
  bool exported_ = false;       // the last exportMesh() returned a mesh ...
  SnapshotId exportedSnapshot_; // ... of this snapshot
};

// ---------------------------------------------------------------------------------------------
// Collision worlds

// kBar and kInsert: a boring bar's cutting body with the spindle oriented (see "Boring bars" in
// machine_sim.h); they take the place of kFlutes then, with the same role (BodyRole::kFlutes).
enum class ToolPart { kNone, kFlutes, kShank, kHolder, kBar, kInsert };

// Which body stands for a boring bar's cutting end during a motion (see "Boring bars").
//   kRevolved      not a boring bar, or its spindle turns: the revolved flutes
//   kOriented      spindle oriented, insert direction known: bar cylinder + insert prism
//   kUnknownAngle  spindle stopped, insert direction not known: the revolved flutes contain
//                  every direction; a contact found with them is "cannot verify"
enum class BoringMode { kRevolved, kOriented, kUnknownAngle };

struct WorldBody {
  CollisionBodyId id;
  std::string name;
  BodyRole role = BodyRole::kMachineBody;
  int link = -1;
  Frame local;                  // body coordinates -> link home coordinates
  bool moving = false;
  ToolPart tool = ToolPart::kNone;
  Box3 localBox;                // body coordinates
  std::vector<Vec2> profile;    // tool parts: the revolved profile given to the world
};

struct World {
  std::unique_ptr<CollisionWorld> cw;
  int movingLink = -1, staticLink = -1;
  bool stockWorld = false;      // static side is the stock alone; tool bodies eroded
  std::vector<WorldBody> bodies;
  std::string label;
  bool stockPending = false;    // the latest stock mesh is not in cw yet (see "Performance")
};

Box3 meshBox(const Mesh& m) { return bounds(m); }
Box3 profileBox(const std::vector<Vec2>& p) {
  Box3 b;
  for (const auto& q : p) {
    b.expand({-q.x, -q.x, q.y});
    b.expand({q.x, q.x, q.y});
  }
  return b;
}

Box3 transformBox(const Box3& b, const Frame& f) {
  Box3 out;
  for (int k = 0; k < 8; ++k)
    out.expand(f.toParent({k & 1 ? b.max.x : b.min.x, k & 2 ? b.max.y : b.min.y, k & 4 ? b.max.z : b.min.z}));
  return out;
}

struct Seg {
  Q a, b;
  double extra = 0.0;           // added clearance (arc chord bound)
  stock::HeightMapStock::Deviation stockDev;  // for the height map's cut (arcChords stockDev)
};

struct Finding {
  IssueKind kind;
  std::size_t world;
  std::size_t body;             // moving body index in the world
  std::string other;
  BodyRole otherRole;
  double distance;
  Q at;
  Vec3 pointMoving, pointOther;   // closest points, static link frame (CollisionWorld world frame)
};

// ---------------------------------------------------------------------------------------------

class Simulator {
 public:
  Simulator(const MachineSimInput& in, const CollisionWorldFactory& factory, const SimOptions& opt)
      : in_(in), setup_(*in.setup), job_(in.setup->job), machine_(in.setup->machine.machine), factory_(factory),
        opt_(opt) {
    // The tool change's xy_move (the machine file's tool_change_xy on a Haas) decides the M06 X/Y
    // move when it is set; the SimOptions value is used only while it is "unset" (machine_sim.h).
    const controller::Dialect* d = in_.interpOptions ? in_.interpOptions->dialect.get() : nullptr;
    if (!d) return;  // the interpreter refused the program: everything stays unset
    const std::string xy = setup::codeParamText(*d, "tool.change", "xy_move");
    if (xy == "stay") opt_.toolChangeXY = ToolChangeXY::kStay;
    else if (xy == "tool_change_position") opt_.toolChangeXY = ToolChangeXY::kMoveToToolChangePosition;
    const std::string skip = setup::codeParamText(*d, "tool.change", "skip_same_tool");
    skipSameTool_ = skip == "on" ? setup::OnOffSetting::kOn : skip == "off" ? setup::OnOffSetting::kOff
                                                                              : setup::OnOffSetting::kUnset;
    const controller::Resolved* g28 = setup::codeParam(*d, "home.reference_return", "cancels_length_offset");
    homeCancelsLength_ = g28 && g28->value.kind == controller::ParamValue::Kind::kBool && g28->value.boolean;
  }

  Result<MachineSimResult> run() {
    res_.interpretedMotions = in_.interp->motions.size();
    motionSeq_.assign(in_.interp->motions.size(), -1);
    // Pass-through for the browser: what the interpreter said and recorded (machine_sim.h).
    res_.interpreterWarnings = in_.interp->warnings;
    res_.events = in_.interp->events;
    res_.offsetChanges = in_.interp->offsetChanges;
    if (const controller::Dialect* d = in_.interpOptions->dialect.get()) {
      auto it = d->powerUp.find("work_offset");
      if (it != d->powerUp.end() && it->second.value.kind == controller::ParamValue::Kind::kText)
        lastWcs_ = curWcs_ = it->second.value.text;
    }
    if (!prepare()) return finish();
    // Single lines only (axis words of a motion's own block, G43/G49 blocks between motions);
    // the program flow comes from the interpreter's motions and events.
    std::string rotaryLetters;   // the interpreter's rotary addresses (empty on a 3-axis machine)
    for (const auto& [a, o] : in_.interpOptions->rotaryAxes) rotaryLetters += a;
    // The block delete switch as the interpreter read it (the dialect's). Unknown: the interpreter
    // refused every '/' line, so its result has none and either reading gives the same lines.
    auto lines = readProgramLines(in_.mainText, in_.interpOptions->mainProgramName, in_.interpOptions->subprograms,
                                  blockDeleteSwitch(*in_.interpOptions).value_or(false), rotaryLetters,
                                  in_.interpOptions->dialect.get());
    if (!lines.ok()) {
      setupIssue("cannot read the program's lines: " + lines.error().message);
      return finish();
    }
    lines_ = std::move(lines).value();
    const auto& motions = in_.interp->motions;
    for (std::size_t mi = 0; mi < motions.size(); ++mi) {
      ++seq_;
      between(mi);
      ++seq_;
      motion(motions[mi], static_cast<long long>(mi));
      if (opt_.progress) opt_.progress(mi + 1, motions.size());
    }
    ++seq_;
    between(motions.size());  // tool changes and offset changes after the last motion
    if (appliedChanges_ != in_.interp->offsetChanges.size() || nextEvent_ != in_.interp->events.size())
      setupIssue("the interpreter's offset changes or events could not be placed between its motions");
    // Final V2 second check on whatever was not committed yet.
    if (stock_) commitStock();
    if (opt_.progress) opt_.progress(motions.size(), motions.size());
    return finish();
  }

 private:
  // ----- setup ---------------------------------------------------------------------------------

  void setupIssue(const std::string& msg) {
    Issue is;
    is.kind = IssueKind::kCannotVerify;
    is.severity = Severity::kCannotVerify;
    is.message = msg;
    addIssue(std::move(is));
  }

  void assume(const std::string& text) {
    if (std::find(res_.assumptions.begin(), res_.assumptions.end(), text) == res_.assumptions.end())
      res_.assumptions.push_back(text);
  }

  bool prepare() {
    if (!setup_.machine.placeholders.empty())
      setupIssue("the machine file has " + std::to_string(setup_.machine.placeholders.size()) +
                 " placeholder value(s) that are not measurements (first: " + setup_.machine.placeholders.front().field +
                 ")");
    if (!job_.placeholders.empty())
      setupIssue("the job file has " + std::to_string(job_.placeholders.size()) +
                 " placeholder value(s) not read off the control (first: " + job_.placeholders.front().field + ")");
    if (job_.machineId != setup_.machine.id) setupIssue("the job is for machine '" + job_.machineId + "', not '" + setup_.machine.id + "'");
    if (!hasKinematics(machine_)) {
      auto st = validate(machine_);
      setupIssue("the machine has no valid kinematic tree" + (st.ok() ? std::string() : ": " + st.error().message));
      return false;
    }
    auto k = KinematicModel::create(machine_);
    if (!k.ok()) {
      setupIssue(k.error().message);
      return false;
    }
    kin_ = std::make_unique<KinematicModel>(std::move(k).value());
    // Accepted: linear X, Y and Z, plus any number of rotary joints (rotary machines, RFC 0010
    // M1; see "Rotary axes" in machine_sim.h). Nothing else.
    bool shapeOk = kin_->linkOfAddress("X") >= 0 && kin_->linkOfAddress("Y") >= 0 && kin_->linkOfAddress("Z") >= 0;
    std::vector<std::string> rotaryAddresses;
    for (const auto& a : kin_->addresses()) {
      const JointType t = kin_->link(static_cast<std::size_t>(kin_->linkOfAddress(a))).joint.type;
      if (a == "X" || a == "Y" || a == "Z") shapeOk = shapeOk && t == JointType::kLinear;
      else if (t == JointType::kRotary) rotaryAddresses.push_back(a);
      else shapeOk = false;
    }
    if (!shapeOk) {
      setupIssue("only machines whose moving joints are linear X, Y and Z, plus rotary joints, are simulated");
      return false;
    }
    rotary_ = !rotaryAddresses.empty();
    if (rotary_ && !prepareRotary(rotaryAddresses)) return false;
    spindle_ = kin_->linkIndex(machine_.spindle.link);
    wp_ = kin_->linkIndex(machine_.workpieceLink);
    for (int a = 0; a < 3; ++a) {
      const Link& l = kin_->link(static_cast<std::size_t>(kin_->linkOfAddress(kAxisName[a])));
      jointMin_[a] = l.joint.min;
      jointMax_[a] = l.joint.max;
      maxFeed_[a] = l.joint.maxFeed;
      rapidRate_[a] = l.joint.rapidRate;
    }
    // Program X/Y/Z must move the tool +X/+Y/+Z relative to the part.
    const Vec3 z0 = gaugeInWorkpiece({0, 0, 0});
    for (int a = 0; a < 3; ++a) {
      Q q{0, 0, 0};
      q[a] = 1.0;
      const Vec3 d = gaugeInWorkpiece(q) - z0;
      const Vec3 e{a == 0 ? 1.0 : 0.0, a == 1 ? 1.0 : 0.0, a == 2 ? 1.0 : 0.0};
      if (!nearlyEqual(d, e, 1e-9)) {
        setupIssue(std::string("machine definition: program +") + kAxisName[a] +
                   " does not move the tool +" + kAxisName[a] + " relative to the workpiece link");
        return false;
      }
    }
    for (const auto& b : machine_.bodies)
      if (b.mesh.indices.empty()) {
        setupIssue("machine body '" + b.name + "' has no mesh (STL not loaded)");
        return false;
      }
    const setup::WorkOffset* setupOffset = setup::findWorkOffset(job_, job_.setupWcs);
    if (!setupOffset) {
      setupIssue("the job's setup work offset " + job_.setupWcs + " is not set");
      return false;
    }
    // Rotary machines: part zero is placed with the table where the work offsets were measured.
    if (rotary_) partPoseRot_ = opt_.workOffsetPose;
    setupOrigin_ = partZero(setupOffset->value);
    // The control's offset tables as the program starts; G10 changes them during the run.
    for (const auto& w : job_.workOffsets) wo_[w.code] = w.value;
    for (const auto& [n, r] : job_.lengthOffsets) hRegs_[n] = r.total();
    // G52 left on the control (Setting 33 HAAS keeps it through power-up, RESET and M30).
    if (!job_.g52AtStart) {
      setupIssue("the job does not say which G52 shift the control starts with (g52_at_start is \"unset\"); every "
                 "position depends on it");
    } else {
      g52Start_ = *job_.g52AtStart;
      if (g52Start_.x != 0 || g52Start_.y != 0 || g52Start_.z != 0)
        assume("a G52 shift of X" + fmt(g52Start_.x) + " Y" + fmt(g52Start_.y) + " Z" + fmt(g52Start_.z) +
               " is in force at program start (job g52_at_start) and is added to every work offset; stock and "
               "fixtures stay where the setup work offset alone puts them");
    }
    if (!machine_.toolChangePosition) assume("the machine file gives no tool-change position: every M06 is 'cannot verify'");

    // Stock.
    if (rotary_) {
      // Dexel stock and posed checks (rotary_replay.h); the height map and the translation
      // worlds below are the 3-axis path.
      erosion_ = opt_.stockResolution * std::sqrt(2.0) / 2.0 + opt_.stockContactTolerance;
      ReplayInput ri;
      ri.machine = &machine_;
      ri.kinematics = kin_.get();
      ri.fixtures = job_.fixtures;
      ri.partOnWorkpieceLink = Frame::translation(setupOrigin_);
      ri.stockBox = job_.stock;
      ri.erosion = erosion_;
      ri.options = opt_;
      ri.snapshots = &res_.stockSnapshots;
      auto rp = RotaryReplay::create(ri, factory_);
      if (!rp.ok()) {
        setupIssue("rotary machine model: " + rp.error().message);
        return false;
      }
      replay_ = std::move(rp).value();
    } else {
      stock_ = std::make_unique<StockTracker>(job_.stock, opt_.stockResolution);
      if (auto st = stock_->init(); !st.ok()) {
        setupIssue("stock: " + st.error().message);
        return false;
      }
      {
        auto v = stock_->initialVolume();
        if (!v.ok()) {
          setupIssue("stock: " + v.error().message);
          return false;
        }
        res_.stockSnapshots.push_back({0, -1, "initial", v.value()});
      }
      erosion_ = opt_.stockResolution * std::sqrt(2.0) / 2.0 + opt_.stockContactTolerance;
      if (!buildWorlds()) return false;
    }

    if (opt_.initialPosition) {
      q_ = {opt_.initialPosition->x, opt_.initialPosition->y, opt_.initialPosition->z};
      assume("the machine starts at X" + fmt(q_[0]) + " Y" + fmt(q_[1]) + " Z" + fmt(q_[2]) + " (given)");
    }
    assume("rapids are checked along the straight line and along the path with every axis at its own rapid rate");
    assume("G28 returns the named axes to machine zero (joint value 0) through the intermediate point");
    assume("a work offset or H change moves only axes commanded afterwards; G43 H and G49 take effect with the "
           "block's Z word (a G43/G49 block without Z makes Z unknown)");
    assume("the physical tool hangs from the gauge line by the tool's gauge length from the job; H is used only for "
           "the control's arithmetic");
    if (job_.toolLengthReference.kind == setup::ToolLengthReferenceKind::kReferenceTool)
      assume("H values are measured from reference tool T" + std::to_string(job_.toolLengthReference.referenceTool) +
             " (H = gauge length - " + fmt(job_.toolLengthReference.referenceGaugeLength) +
             " mm) and work offset Z is set with the reference tool on the part: part zero is at machine Z = "
             "work offset Z - " + fmt(job_.toolLengthReference.referenceGaugeLength) + " mm");
    else if (job_.toolLengthReference.kind == setup::ToolLengthReferenceKind::kTableSetter)
      assume("H values are tool setter readings (H = setter top Z + gauge length, setter top Z " +
             fmt(job_.toolLengthReference.setterTopZ) + " mm) and work offset Z is measured from the setter top: "
             "part zero is at machine Z = work offset Z + setter top Z");
    else
      assume("H values are gauge-line-to-tip lengths: part zero is at machine Z = work offset Z");
    if (rotary_)
      assume("stock contacts are decided to the dexel resolution (" + fmt(opt_.stockResolution) +
             " mm): tool bodies are shrunk by " + fmt(erosion_) + " mm across and along the tool axis against the "
             "stock; the dexel stock's own checks run as well; while a rotary axis turns the stock is cut at sampled "
             "tool poses, which leaves at least the real material");
    else
      assume("stock contacts are decided to the height-map resolution (" + fmt(opt_.stockResolution) +
             " mm): tool bodies are shrunk by " + fmt(erosion_) + " mm against the stock; V2's checks run as well");
    assume("arcs are split into chords within " + fmt(opt_.maxChordDeviation) + " mm, added to every clearance");
    switch (opt_.toolChangeXY) {
      case ToolChangeXY::kUnknown: assume("after M06 the X and Y positions are treated as unknown (Z goes to the tool-change position)"); break;
      case ToolChangeXY::kStay: assume("M06 moves only Z; X and Y stay (given)"); break;
      case ToolChangeXY::kMoveToToolChangePosition: assume("M06 moves X, Y and Z to the tool-change position (given)"); break;
    }
    for (int a = 0; a < 3; ++a)
      if (!(rapidRate_[a] > 0)) assume(std::string("no rapid rate for ") + kAxisName[a] + ": rapids are checked only along the straight line");
    if (const auto& pf = setup_.machine.shopRules.positioningFeed)
      assume("G1/G2/G3 moves at " + fmt(*pf) + " mm/min or more (shop_rules.positioning_feed), outside canned cycles, "
             "are positioning moves: the cutter entering stock on one is reported as a rapid into stock (straight "
             "path, as programmed)");
    else
      assume("every G1/G2/G3 move is a cut (shop_rules.positioning_feed unset): a positioning move written as G1 "
             "through stock is not reported");
    prepareToolChanger();
    return true;
  }

  // ----- tool changer (see "Tool changer" in machine_sim.h) -------------------------------------

  void prepareToolChanger() {
    const auto& spec = setup_.machine.toolChanger;
    if (!spec) {
      assume("the machine file has no tool_changer: the carousel and the tools hanging in it are not checked at M06");
      return;
    }
    changerOn_ = true;
    if (rotary_) {
      changerWhy_ = "the tool changer check is not modelled on machines with rotary joints yet";
      return;
    }
    for (const auto& l : machine_.links)
      if (l.parent.empty()) root_ = kin_->linkIndex(l.name);
    if (root_ < 0) {
      changerWhy_ = "the machine has no root link to fix the tool changer to";
      return;
    }
    // The envelope is placed once relative to the spindle at the tool-change Z, and table-side
    // bodies are bounded by their height: both need a head that moves only in Z and X/Y joints
    // that move only horizontally (true for the 3-axis VMC; checked, not assumed).
    const Vec3 g0 = gaugeInRoot({0, 0, 0}), gx = gaugeInRoot({1, 0, 0}), gy = gaugeInRoot({0, 1, 0});
    if (!nearlyEqual(Vec2{g0.x, g0.y}, Vec2{gx.x, gx.y}, 1e-9) || !nearlyEqual(Vec2{g0.x, g0.y}, Vec2{gy.x, gy.y}, 1e-9)) {
      changerWhy_ = "the tool changer check is modelled only for machines whose head does not move in X or Y";
      return;
    }
    for (std::size_t li = 0; li < machine_.links.size(); ++li) {
      const int L = static_cast<int>(li);
      const double z0 = linkInRoot({0, 0, 0}, L).origin.z;
      if (std::fabs(linkInRoot({1, 0, 0}, L).origin.z - z0) > 1e-9 || std::fabs(linkInRoot({0, 1, 0}, L).origin.z - z0) > 1e-9) {
        changerWhy_ = "the tool changer check is modelled only for machines whose X and Y axes move horizontally";
        return;
      }
    }
    // Longest gauge length and largest radius of every tool of the job: during the exchange the
    // old tool and every other tool hang in the carousel (the new one until it is taken).
    for (const auto& [n, a] : *in_.assemblies) {
      double r = std::max(0.5 * a.cutter.diameter, 0.5 * a.cutter.shankDiameter);
      for (const auto& p : a.holder.profile) r = std::max(r, p.x);
      maxToolRadius_ = std::max(maxToolRadius_, r);
      if (a.gaugeLength > maxGauge_) {
        maxGauge_ = a.gaugeLength;
        maxGaugeTool_ = n;
      }
    }
    // H registers the job's tools do not use: tools left in the carousel from other jobs, when
    // the job file carries the whole TOOL OFFSET page. Their length follows from H = S + L; their
    // radius is unknown, so with any of them only the height bound is used (fail closed).
    std::set<int> usedH;
    for (const auto& t : job_.tools) usedH.insert(t.lengthOffset);
    const double s = job_.toolLengthReference.offset();
    for (const auto& [h, reg] : job_.lengthOffsets) {
      if (usedH.count(h)) continue;
      const bool isReference = job_.toolLengthReference.kind == setup::ToolLengthReferenceKind::kReferenceTool &&
                               h == job_.toolLengthReference.referenceTool;
      if (reg.total() == 0.0 && !isReference) continue;   // an empty row: no tool measured
      ++offsetOnlyTools_;
      const double l = reg.total() - s;
      if (l > maxGauge_) {
        maxGauge_ = l;
        maxGaugeTool_ = h;
      }
    }
    using setup::isPlaceholder;
    const auto& mf = setup_.machine;
    undersideKnown_ = !isPlaceholder(mf, "tool_changer.underside_z");
    changerKnown_ = undersideKnown_ && !isPlaceholder(mf, "tool_changer.center_in") &&
                    !isPlaceholder(mf, "tool_changer.center_parked") && !isPlaceholder(mf, "tool_changer.diameter");
    // Table side: fixtures and machine bodies on links that move relative to the carousel (not on
    // the root's rigid group, not on the spindle's). The stock is added per check.
    for (const auto& f : job_.fixtures) {
      auto mesh = setup::tessellate(f.shape);
      if (!mesh.ok()) {
        changerWhy_ = "fixture '" + f.name + "': " + mesh.error().message;
        return;
      }
      auto geom = std::make_shared<CollisionGeometry>();
      geom->mesh = std::move(mesh).value();
      tableBodies_.push_back({f.name, BodyRole::kFixture, wp_, Frame::translation(setupOrigin_), geom, meshBox(geom->mesh)});
    }
    for (const auto& mb : machine_.bodies) {
      const int link = kin_->linkIndex(mb.link);
      if (kin_->rigidlyConnected(link, root_) || kin_->rigidlyConnected(link, spindle_)) continue;
      auto geom = std::make_shared<CollisionGeometry>();
      geom->mesh = mb.mesh;
      tableBodies_.push_back({mb.name, BodyRole::kMachineBody, link, mb.placement, geom, meshBox(mb.mesh)});
    }
    const std::string tools = "the longest tool (T" + std::to_string(maxGaugeTool_) + ", gauge length " +
                              fmt(maxGauge_) + " mm) and the largest tool radius of the job (" + fmt(maxToolRadius_) + " mm)";
    assume("tool changer (umbrella, " + std::to_string(spec->pockets) +
           " pockets): at every M06 the carousel, its straight slide between parked and in, and the tools hanging in "
           "it are one envelope; the pockets hold the job's tools" +
           (offsetOnlyTools_ ? " and " + std::to_string(offsetOnlyTools_) +
                                   " other tool(s) whose H is in the job file (length L = H - S)"
                             : std::string()) +
           ", hanging from the spindle gauge line at the tool-change Z, sized by " + tools +
           " (a tool in the carousel whose H is not in the job file, or is stale, is not seen)");
    if (offsetOnlyTools_)
      assume("the radius of a tool known only by its H is unknown: every M06 uses the height bound (everything on "
             "the table more than " + fmt(opt_.nearMissClearance) + " mm below the lowest point the changer may reach)");
    if (!changerKnown_)
      assume("tool changer geometry is a placeholder: an M06 verifies only if everything on the table stays more than " +
             fmt(opt_.nearMissClearance) + " mm below the lowest point the changer may reach (tool-change gauge line - " +
             "longest tool - " + (undersideKnown_ ? std::string("or the carousel underside if lower") :
                                                    fmt(kUnknownChangerMargin) + " mm margin") + ")");
  }

  Frame linkInRoot(const Q& q, int link) const {
    const auto p = poses(q);
    return compose(inverse(p[static_cast<std::size_t>(root_)]), p[static_cast<std::size_t>(link)]);
  }
  Vec3 gaugeInRoot(const Q& q) const { return linkInRoot(q, spindle_).toParent(machine_.spindle.gaugePoint); }

  // At an M06, with the axes where they stand during the change (`change`: Z at the tool-change
  // position, X/Y as the machine file says, NaN when unknown), with the stock as cut so far.
  // Reports on the M06 line. Z must be known (the bound below compares heights; a NaN would
  // compare false and pass, and posing the machine at NaN is an error).
  void checkToolChanger(const std::string& program, int line, long long nextMotion, const Q& change) {
    if (!changerOn_) return;
    auto cannotHere = [&](const std::string& why) { cannot(program, line, nextMotion, "tool changer: " + why); };
    if (!changerWhy_.empty()) return cannotHere(changerWhy_);
    if (!known(change[2])) return cannotHere("Z is not known at this M06");
    const auto& spec = *setup_.machine.toolChanger;
    // Table pose: X/Y as they stand (0 if unknown; then only heights are used, which do not
    // depend on X/Y, checked in prepareToolChanger).
    const bool xyKnown = known(change[0]) && known(change[1]);
    const Q at{xyKnown ? change[0] : 0.0, xyKnown ? change[1] : 0.0, change[2]};
    const Vec3 g = gaugeInRoot(at);
    const double tips = g.z - maxGauge_;
    // Stock as cut so far; the job's stock box when there is no export yet or tracking stopped
    // (the uncut box contains every later stock).
    std::optional<TableBody> stock;
    if (!stockGone_ || stockBroken_) {
      std::shared_ptr<const CollisionGeometry> geom = stockBroken_ ? nullptr : stockGeometry_;
      if (!geom) {
        auto box = std::make_shared<CollisionGeometry>();
        box->mesh = boxMesh(job_.stock.min, job_.stock.max);
        geom = box;
      }
      stock = TableBody{"stock", BodyRole::kStock, wp_, Frame::translation(setupOrigin_), geom, meshBox(geom->mesh)};
    }
    std::vector<const TableBody*> bodies;
    for (const auto& b : tableBodies_) bodies.push_back(&b);
    if (stock) bodies.push_back(&*stock);
    auto posed = [&](const TableBody& b) { return compose(linkInRoot(at, b.link), b.local); };

    if (!changerKnown_ || !xyKnown || offsetOnlyTools_) {
      // Bound (no X/Y geometry): the changer may be anywhere in X/Y; it reaches no lower than zLow.
      const double zLow = undersideKnown_ ? std::min(g.z + spec.undersideZ, tips) : tips - kUnknownChangerMargin;
      const TableBody* highest = nullptr;
      double top = -std::numeric_limits<double>::infinity();
      for (const TableBody* b : bodies) {
        const double z = transformBox(b->localBox, posed(*b)).max.z;
        if (z > top) top = z, highest = b;
      }
      if (highest && top >= zLow - opt_.nearMissClearance)
        cannotHere(std::string(!changerKnown_ ? "its geometry is a placeholder"
                               : !xyKnown     ? "X/Y are not known at this M06"
                                              : "a tool known only by its H has no known radius") +
                   ", and '" + highest->name + "' reaches machine Z " + fmt(top) + ", not more than " +
                   fmt(opt_.nearMissClearance) + " mm below Z " + fmt(zLow) +
                   ", the lowest point the carousel or a tool hanging in it may reach");
      return;
    }
    ChangerEnvelope env;
    env.a = {g.x + spec.centerParked.x, g.y + spec.centerParked.y};
    env.b = {g.x + spec.centerIn.x, g.y + spec.centerIn.y};
    env.radius = 0.5 * spec.diameter + maxToolRadius_;
    env.zLow = std::min(g.z + spec.undersideZ, tips);
    env.zHigh = g.z + kChangerEnvelopeAbove;
    auto mesh = envelopeMesh(env);
    if (!mesh.ok()) return cannotHere(mesh.error().message);
    const Box3 envBox = meshBox(mesh.value());
    std::unique_ptr<CollisionWorld> cw = factory_();
    if (!cw) return cannotHere("the collision world factory returned nothing");
    CollisionGeometry eg;
    eg.mesh = std::move(mesh).value();
    auto envId = cw->addBody("tool changer", eg, 1);
    if (!envId.ok()) return cannotHere(envId.error().message);
    std::map<CollisionBodyId, const TableBody*> byId;
    for (const TableBody* b : bodies) {
      const Frame pose = posed(*b);
      // Box prefilter: the box distance is a lower bound on the true distance, so a body skipped
      // here could not be reported by the exact query below.
      if (boxDistance(envBox, transformBox(b->localBox, pose)) > opt_.nearMissClearance + kLevel1Margin) continue;
      auto id = cw->addBody(b->name, *b->geom, 2);   // table bodies share a group: never paired
      if (!id.ok()) return cannotHere("'" + b->name + "': " + id.error().message);
      if (auto st = cw->setPose(id.value(), pose); !st.ok()) return cannotHere(st.error().message);
      byId[id.value()] = b;
    }
    if (byId.empty()) return;
    auto found = cw->query(opt_.nearMissClearance);
    if (!found.ok()) return cannotHere(found.error().message);
    const Frame rootPose = poses(at)[static_cast<std::size_t>(root_)];
    const Frame wpInv = inverse(poses(at)[static_cast<std::size_t>(wp_)]);
    Motion pseudo;
    pseudo.wcs = lastWcs_;
    pseudo.localShift = lastShift_;
    const Vec3 zero = workZero(pseudo);
    for (const Proximity& p : found.value()) {
      const bool envFirst = p.first == envId.value();
      if (!envFirst && p.second != envId.value()) continue;
      const auto it = byId.find(envFirst ? p.second : p.first);
      if (it == byId.end()) continue;
      const TableBody& b = *it->second;
      Issue is;
      is.kind = p.distance <= 0.0 ? IssueKind::kToolChangerContact : IssueKind::kNearMiss;
      is.severity = is.kind == IssueKind::kNearMiss ? Severity::kWarning : Severity::kError;
      is.program = program;
      is.line = line;
      is.motionIndex = nextMotion;
      is.bodies = {"tool changer", b.name};
      is.roles = {BodyRole::kMachineBody, b.role};
      is.distance = p.distance;
      is.axes = axes(change);
      fillContext(is, &pseudo);
      if (b.role == BodyRole::kStock) is.stockSnapshot = stockLabel();
      is.hasContactPoint = true;
      is.contactMachine = rootPose.toParent(envFirst ? p.pointOnSecond : p.pointOnFirst);
      is.movingPointMachine = rootPose.toParent(envFirst ? p.pointOnFirst : p.pointOnSecond);
      is.contactWork = wpInv.toParent(is.contactMachine) - zero;
      is.movingPointWork = wpInv.toParent(is.movingPointMachine) - zero;
      is.message = where(program, line) + ": " + issueKindName(is.kind) + ": tool changer / " + b.name +
                   (is.kind == IssueKind::kNearMiss ? " within " + fmt(p.distance) + " mm" : "") +
                   " at M06, table at X" + fmt(change[0]) + " Y" + fmt(change[1]) +
                   " (carousel, its slide and the tools hanging in it down to machine Z " + fmt(env.zLow) +
                   "; longest tool T" + std::to_string(maxGaugeTool_) + ", gauge length " + fmt(maxGauge_) + " mm)";
      addIssue(std::move(is));
    }
  }

  // A feed move the shop's post writes for positioning (see ShopRules::positioningFeed and
  // "Contacts" in machine_sim.h): a linear or arc move, not from a canned cycle, at or above
  // the positioning feed. 1e-9 relative: F300. in inch is 300 x 25.4 mm/min, which may round a
  // hair below 7620.
  bool positioningMove(const Motion& m) const {
    const auto& pf = setup_.machine.shopRules.positioningFeed;
    if (!pf || m.fromCycle) return false;
    if (m.kind != MotionKind::kLinear && m.kind != MotionKind::kArc) return false;
    return m.feed >= *pf * (1.0 - 1e-9);
  }

  // Joint values for the kinematic model.
  // Rotary machines: the table stands at partPoseRot_ (the work-offset pose); poses() is used
  // there only to place part zero (every other pose goes through rotary_replay.h).
  JointValues jv(const Q& q) const {
    JointValues v{{"X", q[0]}, {"Y", q[1]}, {"Z", q[2]}};
    for (const auto& [a, r] : partPoseRot_) v[a] = r;
    return v;
  }
  // Every joint: X/Y/Z from q, rotary joints from rot.
  static JointValues joints(const Q& q, const JointValues& rot) {
    JointValues v = rot;
    v["X"] = q[0];
    v["Y"] = q[1];
    v["Z"] = q[2];
    return v;
  }

  std::vector<Frame> poses(const Q& q) const { return kin_->linkPoses(jv(q)).value(); }

  Vec3 gaugeInWorkpiece(const Q& q) const {
    const auto p = poses(q);
    const Vec3 g = p[static_cast<std::size_t>(spindle_)].toParent(machine_.spindle.gaugePoint);
    return inverse(p[static_cast<std::size_t>(wp_)]).toParent(g);
  }
  // Part zero of a work offset in workpiece-link home coordinates: where the gauge point is
  // (no tool length) when the axes stand at the offset's X/Y and at Z = offset.z + S.
  // Why + S: the control puts the gauge line at Zprog + offset.z + H. The shop's H is
  // S + L (S = 0 for "tool_length", the setter top Z for "table_setter"), and the real tip
  // hangs L below the gauge line, so the real tip is at Zprog + offset.z + S in gauge-point
  // terms: program Z0 is where the gauge point stands at Z = offset.z + S. A wrong H then shows
  // up as a real tip off by (H - S - L), which the tool length check reports and the sweeps
  // see. The same formula holds for every work offset; only the setup WCS places bodies.
  Vec3 partZero(Vec3 offset) const {
    return gaugeInWorkpiece({offset.x, offset.y, offset.z + job_.toolLengthReference.offset()});
  }

  // Part zero of the motion's work offset (plus shifts) for contact points in work coordinates;
  // NaN when the offset is not known on every axis (a G10 on an offset the job does not give
  // leaves the other axes NaN, and posing the machine at NaN is an error).
  Vec3 workZero(const Motion& m) const {
    Vec3 off;
    std::string why;
    if (!offsetOf(m, off, why) || !allKnown({off.x, off.y, off.z})) return Vec3{kNaN, kNaN, kNaN};
    return partZero(off);
  }

  Frame toolLocal(double gaugeLength) const {
    const Vec3 dir = normalized(machine_.spindle.toolDirection);
    Frame f;
    f.origin = machine_.spindle.gaugePoint + dir * gaugeLength;
    f.z = -dir;
    const Vec3 helper = std::fabs(f.z.z) > 0.9 ? Vec3{0, 1, 0} : Vec3{0, 0, 1};
    f.x = normalized(cross(helper, f.z));
    f.y = cross(f.z, f.x);
    return f;
  }

  bool buildWorlds() {
    struct Spec {
      std::string name;
      BodyRole role;
      int link;
      CollisionGeometry geom;
      Frame local;
      ToolPart tool = ToolPart::kNone;
    };
    // Placeholder tool geometry until the first M06 (never swept while no tool is known).
    ToolAssembly dummy;
    dummy.cutter.diameter = 1.0;
    dummy.cutter.fluteLength = 1.0;
    dummy.gaugeLength = 3.0;
    dummy.stickOut = 2.0;
    dummy.holder.profile = {{1.0, 0.0}, {1.0, 1.0}};
    auto prof = toolProfiles(dummy).value();
    std::vector<Spec> specs;
    for (const auto& b : machine_.bodies) {
      CollisionGeometry g;
      g.mesh = b.mesh;
      const int link = kin_->linkIndex(b.link);
      specs.push_back({b.name, link == spindle_ ? BodyRole::kSpindleBody : BodyRole::kMachineBody, link, g,
                       b.placement});
    }
    for (const auto& f : job_.fixtures) {
      auto mesh = setup::tessellate(f.shape);
      if (!mesh.ok()) {
        setupIssue("fixture '" + f.name + "': " + mesh.error().message);
        return false;
      }
      CollisionGeometry g;
      g.mesh = mesh.value();
      specs.push_back({f.name, BodyRole::kFixture, wp_, g, Frame::translation(setupOrigin_)});
    }
    {
      CollisionGeometry g;
      g.mesh = boxMesh(job_.stock.min, job_.stock.max);  // the uncut height map, exactly
      specs.push_back({"stock", BodyRole::kStock, wp_, g, Frame::translation(setupOrigin_)});
    }
    const Frame tl = toolLocal(dummy.gaugeLength);
    auto revolved = [](const std::vector<Vec2>& p) {
      CollisionGeometry g;
      g.kind = CollisionGeometry::Kind::kRevolved;
      g.profile = p;
      return g;
    };
    specs.push_back({"flutes", BodyRole::kFlutes, spindle_, revolved(prof.flutes), tl, ToolPart::kFlutes});
    specs.push_back({"shank", BodyRole::kShank, spindle_, revolved(*prof.shank), tl, ToolPart::kShank});
    specs.push_back({"holder", BodyRole::kHolder, spindle_, revolved(prof.holder), tl, ToolPart::kHolder});
    // A boring bar's oriented cutting body (inactive unless the spindle tool is a boring bar with
    // its spindle oriented; setTool gives the real geometry).
    specs.push_back({"boring bar", BodyRole::kFlutes, spindle_, revolved(prof.flutes), tl, ToolPart::kBar});
    {
      CollisionGeometry g;
      g.mesh = boxMesh({0, -0.5, 0}, {1, 0.5, 1});
      specs.push_back({"insert", BodyRole::kFlutes, spindle_, g, tl, ToolPart::kInsert});
    }

    std::vector<int> carriers;
    for (const auto& s : specs)
      if (std::find(carriers.begin(), carriers.end(), s.link) == carriers.end()) carriers.push_back(s.link);
    std::sort(carriers.begin(), carriers.end());
    auto count = [&](int link) {
      return std::count_if(specs.begin(), specs.end(), [link](const Spec& s) { return s.link == link; });
    };
    auto add = [&](World& w, const Spec& s, bool moving) -> bool {
      const bool tool = s.tool != ToolPart::kNone;
      CollisionGeometry g = s.geom;
      const bool revolvedTool = tool && g.kind == CollisionGeometry::Kind::kRevolved;
      if (revolvedTool && w.stockWorld) {
        auto e = erodeProfile(g.profile, erosion_, opt_.stockContactTolerance);
        if (!e.ok()) return false;
        g.profile = e.value();
      }
      auto id = w.cw->addBody(s.name, g, tool ? kToolGroup : s.link + 1);
      if (!id.ok()) {
        setupIssue("collision world (" + w.label + "): body '" + s.name + "': " + id.error().message);
        return false;
      }
      WorldBody wb;
      wb.id = id.value();
      wb.name = s.name;
      wb.role = s.role;
      wb.link = s.link;
      wb.local = s.local;
      wb.moving = moving;
      wb.tool = s.tool;
      wb.localBox = revolvedTool ? profileBox(g.profile) : meshBox(g.mesh);
      if (revolvedTool) wb.profile = g.profile;
      if (!moving) {
        if (auto st = w.cw->setPose(wb.id, s.local); !st.ok()) {
          setupIssue("collision world: " + st.error().message);
          return false;
        }
      }
      w.bodies.push_back(std::move(wb));
      return true;
    };
    for (std::size_t i = 0; i < carriers.size(); ++i)
      for (std::size_t j = i + 1; j < carriers.size(); ++j) {
        const int a = carriers[i], b = carriers[j];
        if (kin_->rigidlyConnected(a, b)) continue;
        int mov = a, sta = b;
        if (b == spindle_ || (a != spindle_ && count(b) < count(a))) std::swap(mov, sta);
        const bool toolPair = (mov == spindle_ && sta == wp_);
        for (int pass = 0; pass < (toolPair ? 2 : 1); ++pass) {
          World w;
          w.cw = factory_();
          if (!w.cw) {
            setupIssue("the collision world factory returned nothing");
            return false;
          }
          w.movingLink = mov;
          w.staticLink = sta;
          w.stockWorld = toolPair && pass == 1;
          w.label = kin_->link(static_cast<std::size_t>(mov)).name + " vs " +
                    kin_->link(static_cast<std::size_t>(sta)).name + (w.stockWorld ? " (stock)" : "");
          bool anyStatic = false;
          for (const auto& s : specs) {
            if (s.link == mov) {
              if (!add(w, s, true)) return false;
            } else if (s.link == sta) {
              const bool isStock = s.role == BodyRole::kStock;
              if (toolPair && isStock != w.stockWorld) continue;
              if (!add(w, s, false)) return false;
              anyStatic = true;
            }
          }
          if (!anyStatic) continue;
          // The tool never moves relative to the spindle-link bodies.
          for (const auto& x : w.bodies)
            for (const auto& y : w.bodies)
              if (x.tool != ToolPart::kNone && y.tool == ToolPart::kNone && y.link == spindle_ && x.moving && y.moving)
                if (auto st = w.cw->ignorePair(x.id, y.id); !st.ok()) {
                  setupIssue("collision world: " + st.error().message);
                  return false;
                }
          worlds_.push_back(std::move(w));
        }
      }
    return true;
  }

  // ----- issues --------------------------------------------------------------------------------

  void addIssue(Issue is) {
    keys_.push_back(seq_);
    res_.issues.push_back(std::move(is));
  }

  std::vector<AxisPosition> axes(const Q& q) const {
    std::vector<AxisPosition> out{{"X", q[0]}, {"Y", q[1]}, {"Z", q[2]}};
    for (const auto& [a, v] : rot_) out.push_back({a, v});   // rotary machines only
    return out;
  }

  void fillContext(Issue& is, const Motion* m) const {
    is.tool = tool_;
    if (m) {
      is.workOffset = m->wcs;
      if (auto w = wo_.find(m->wcs); w != wo_.end()) is.workOffsetValue = w->second;  // as G10 left it
      is.localShift = g52Start_ + m->localShift;
    }
    if (lengthComp_ && hKnown_) {
      is.lengthOffset = hRegister_;
      is.lengthOffsetValue = hValue_;
    }
  }

  void cannot(const std::string& program, int line, long long motion, const std::string& msg, const Motion* m = nullptr) {
    Issue is;
    is.kind = IssueKind::kCannotVerify;
    is.severity = Severity::kCannotVerify;
    is.program = program;
    is.line = line;
    is.motionIndex = motion;
    is.axes = axes(q_);
    fillContext(is, m);
    is.message = where(program, line) + ": cannot verify: " + msg;
    addIssue(std::move(is));
  }

  // ----- offset changes, events, and tool length state between motions --------------------
  //
  // The interpreter reports every motion with the modal state of its block (wcs, G90/G91,
  // G43/H, tool, G28/G53 block, local shift) and, between motions, its events (tool changes,
  // stops, ...) and offset changes (G10, G52, G92), each with the number of motions emitted
  // before it. V4 replays those in order. Two facts are not on the motions (needed change, V6):
  // which axis words a block names, and G43/G49 blocks that do not move Z. Both are read from
  // single lines (line_words.h): the motion's own line, and the lines between two motions when
  // the flow between them is plain sequential (same program, no M97/M98/M99 on the way).

  // Effective offset of a motion: work offset (as G10 left it) + G52 at start + G52/G92 shift.
  // Axes of the work offset that are not known (NaN) are reported by machineOf() when placed.
  bool offsetOf(const Motion& m, Vec3& out, std::string& why) const {
    auto it = wo_.find(m.wcs);
    if (it == wo_.end()) {
      why = m.wcs + " is not set in the job";
      return false;
    }
    out = it->second + g52Start_ + m.localShift;
    return true;
  }

  // G10 L2/L20 (work offsets; NaN axis = untouched; incremental adds), G10 L10/L11 (H geometry /
  // wear), G10 L12/L13 (D: the interpreter refuses any later use of a changed D, nothing to
  // place), G52 / G92 (carried on every motion as Motion::localShift; refused here when the job
  // starts with a non-zero G52, because the interpreter starts its G52 from zero). Nothing moves.
  void applyOffsetChange(const OffsetChange& c, std::size_t nextMotion) {
    const long long next = static_cast<long long>(nextMotion);
    switch (c.kind) {
      case OffsetChangeKind::kWorkOffset: {
        auto it = wo_.find(c.target);
        const bool had = it != wo_.end();
        Vec3 v = had ? it->second : Vec3{kNaN, kNaN, kNaN};
        double* comps[3] = {&v.x, &v.y, &v.z};
        const double given[3] = {c.xyz.x, c.xyz.y, c.xyz.z};
        for (int a = 0; a < 3; ++a) {
          if (!known(given[a])) continue;
          *comps[a] = c.incremental ? *comps[a] + given[a] : given[a];  // NaN stays NaN
        }
        if (!had || !allKnown({v.x, v.y, v.z}))
          woWhy_[c.target] = "G10 at " + where(c.program, c.line) + " changed it, but the job does not give its old value";
        wo_[c.target] = v;
        assume("G10 work offset changes are applied as the interpreter records them (" + where(c.program, c.line) +
               ": " + c.target + "); the part does not move, only where the program sends the tool");
        break;
      }
      case OffsetChangeKind::kToolLength:
      case OffsetChangeKind::kToolLengthWear: {
        const int reg = std::atoi(c.target.c_str() + 1);
        auto jt = job_.lengthOffsets.find(reg);
        if (jt == job_.lengthOffsets.end() || !known(c.value)) {
          hRegs_.erase(reg);
          hWhy_[reg] = "G10 at " + where(c.program, c.line) + " changed H" + std::to_string(reg) +
                       ", but the job does not give its other part (geometry / wear)";
          break;
        }
        // Keep geometry and wear apart, as the control does.
        auto& r = hParts_.emplace(reg, jt->second).first->second;
        double& part = c.kind == OffsetChangeKind::kToolLength ? r.geometry : r.wear;
        part = c.incremental ? part + c.value : c.value;
        hRegs_[reg] = r.total();
        break;
      }
      case OffsetChangeKind::kDiameter:
      case OffsetChangeKind::kDiameterWear:
        break;
      case OffsetChangeKind::kLocalShift:
      case OffsetChangeKind::kG92Shift:
        if (g52Start_.x != 0 || g52Start_.y != 0 || g52Start_.z != 0)
          cannot(c.program, c.line, next,
                 c.target + " while the job's G52 at start is not zero: the interpreter models G52 and G92 from a zero "
                            "G52, so the shifts after this block are not known");
        break;
    }
  }

  // Tool length state as a G43 / G49 block leaves it (the dialect's length.positive with its H
  // word, or length.cancel).
  void setLengthFromBlock(const BlockWords& b, const std::string& program) {
    if (b.has("length.cancel")) {
      lengthComp_ = false;
      hRegister_ = -1;
    } else if (b.has("length.positive")) {
      lengthComp_ = true;
      hRegister_ = b.get('H') ? static_cast<int>(std::lround(*b.get('H'))) : -1;
    }
    lengthProgram_ = program;
    lengthLine_ = b.line;
    refreshH();
  }

  // H value of the current register from the (possibly G10-changed) table.
  void refreshH() {
    hKnown_ = true;
    hValue_ = 0.0;
    lengthWhy_.clear();
    if (!lengthComp_ || hRegister_ == 0) return;
    if (hRegister_ < 0) {
      hKnown_ = false;
      lengthWhy_ = "G43 without an H register";
      return;
    }
    auto it = hRegs_.find(hRegister_);
    if (it == hRegs_.end()) {
      hKnown_ = false;
      auto w = hWhy_.find(hRegister_);
      lengthWhy_ = w != hWhy_.end() ? w->second : "H" + std::to_string(hRegister_) + " is not set in the job";
      return;
    }
    hValue_ = it->second;
  }

  // Effective H (0 when G49 or not known) for "did this change move Z?".
  double hNow() const { return lengthComp_ && hKnown_ ? hValue_ : 0.0; }

  // A G43 / G49 block without a Z move: the control may move Z to apply the change (not
  // modelled), so Z is unknown afterwards unless nothing changes (G49 with no offset active).
  void lengthBlockWithoutZ(const BlockWords& b, const std::string& program) {
    const bool wasActive = lengthComp_ && (!hKnown_ || hValue_ != 0.0);
    const BlockCode* cancel = b.find("length.cancel");
    const BlockCode* positive = b.find("length.positive");
    setLengthFromBlock(b, program);
    if (cancel && !wasActive) return;
    zMayHaveMoved(program, b.line, (cancel ? cancel->code : positive ? positive->code : std::string("?")) + " without a Z word");
  }

  // The motion's own block switches G43/G49 and places Z with it, so the change takes effect
  // on this Z move (V4 assumption, stated): a straight G0/G1 with a Z word, G28 with Z (home
  // ignores H), or G53 with Z (machine coordinates).
  static bool ownBlockPlacesZ(const Motion& m, const BlockWords& b) {
    if (m.machineCoords) return known(m.machineTo.z);
    if (!b.get('Z')) return false;
    if (m.g28Block) return true;
    return (m.kind == MotionKind::kRapid || m.kind == MotionKind::kLinear) && !m.fromCycle && !m.cutterComp;
  }

  // Lines strictly between two motions when the control runs them in plain file order: same
  // program, the earlier line before the later one, and no M97/M98/M99 on the earlier line or in
  // between (M02/M30 end a trailing range). nullopt when the flow between them is not plain.
  struct Gap {
    std::string program;
    int from = 0, to = 0;              // lines from+1 .. to-1
  };
  std::optional<Gap> sequentialGap(std::size_t k, const std::vector<const InterpEvent*>& evs) const {
    const auto& motions = in_.interp->motions;
    const std::string& mainName = in_.interpOptions->mainProgramName;
    Gap g;
    g.program = k > 0 ? motions[k - 1].program : mainName;
    g.from = k > 0 ? motions[k - 1].line : 0;
    const bool trailing = k >= motions.size();
    if (!lines_.hasProgram(g.program)) return std::nullopt;
    if (!trailing) {
      const Motion& cur = motions[k];
      if (cur.program != g.program) return std::nullopt;
      g.to = cur.line;
      if (g.to < g.from) return std::nullopt;
      if (g.to == g.from) {
        // Same line: one block that emitted several motions (cycle, G28, comp), else a loop.
        const Motion& prev = motions[k - 1];
        if (!(cur.fromCycle || cur.g28Block || cur.cutterComp || prev.cutterComp)) return std::nullopt;
      }
    } else {
      g.to = lines_.lineCount(g.program) + 1;
    }
    auto flow = [](const BlockWords* b) { return b && b->has("call."); };   // subprogram call or return
    if (k > 0 && g.to != g.from && flow(lines_.at(g.program, g.from))) return std::nullopt;
    for (int l = g.from + 1; l < g.to; ++l) {
      const BlockWords* b = lines_.at(g.program, l);
      if (flow(b)) return std::nullopt;
      if (trailing && b && b->has("program.end")) {
        g.to = l + 1;
        break;
      }
    }
    // Events between the two motions come from blocks after the earlier motion (its own block
    // included: M codes act after the motion) and before the later one.
    for (const InterpEvent* e : evs)
      if (e->program != g.program || e->line < g.from || (e->line >= g.to && e->line != g.from)) return std::nullopt;
    return g;
  }

  // Everything the control does between motion k-1 and motion k (k == motions.size(): after the
  // last motion), in program order.
  void between(std::size_t k) {
    const auto& motions = in_.interp->motions;
    const Motion* cur = k < motions.size() ? &motions[k] : nullptr;
    const long long next = static_cast<long long>(k);
    ownBlockLengthChange_ = false;
    // 0. The reference return cancels tool length compensation when the dialect's
    //    home.reference_return cancels_length_offset is true (on a Haas: G28, the machine file's
    //    g28_cancels_length_offset), after the block's own moves: the same rule as the
    //    interpreter. Nothing moves; Z is placed by machine position after it.
    if (k > 0 && motions[k - 1].g28Block && motions[k - 1].kind == MotionKind::kHome &&
        homeCancelsLength_ && lengthComp_) {
      lengthComp_ = false;
      hRegister_ = -1;
      lengthProgram_ = motions[k - 1].program;
      lengthLine_ = motions[k - 1].line;
      refreshH();
    }
    // 1. Offset changes before motion k. They move nothing; order against the events below does
    //    not matter (M06 moves in machine coordinates).
    const auto& changes = in_.interp->offsetChanges;
    while (appliedChanges_ < changes.size() && changes[appliedChanges_].motionIndex <= k)
      applyOffsetChange(changes[appliedChanges_++], k);
    if (cur && cur->offsetChanges != appliedChanges_)
      cannot(cur->program, cur->line, next, "the interpreter's offset changes are out of step with its motions", cur);

    // 2. Events, and G43/G49 blocks without motion, between the two motions.
    const auto& events = in_.interp->events;
    std::vector<const InterpEvent*> evs;
    while (nextEvent_ < events.size() && events[nextEvent_].motionIndex <= k) evs.push_back(&events[nextEvent_++]);
    const std::optional<Gap> gap = sequentialGap(k, evs);
    if (gap) {
      // Plain file order: interleave G43/G49 lines and events by line. A G43/G49 in a block that
      // also holds the event (e.g. "T2 M06 G43 H2") acts first (M codes act after the block).
      struct Item {
        int line;
        int order;                     // 0: G43/G49 line, 1: event, 2: M03/M04 line (after the
                                       // block's M06 event)
        std::size_t index;
      };
      std::vector<Item> items;
      for (int l = gap->from + 1; l < gap->to; ++l) {
        const BlockWords* b = lines_.at(gap->program, l);
        if (b && b->get('S')) sWord_ = SWord::kSeen;
        if (b && isLengthBlock(*b)) items.push_back({l, 0, 0});
        if (b && (b->has("spindle.cw") || b->has("spindle.ccw"))) items.push_back({l, 2, 0});
      }
      for (std::size_t i = 0; i < evs.size(); ++i) items.push_back({evs[i]->line, 1, i});
      std::stable_sort(items.begin(), items.end(), [](const Item& x, const Item& y) {
        return x.line != y.line ? x.line < y.line : x.order < y.order;
      });
      for (const Item& it : items) {
        if (it.order == 0) lengthBlockWithoutZ(*lines_.at(gap->program, it.line), gap->program);
        else if (it.order == 1) handleEvent(*evs[it.index], next);
        else referenceToolTurns(gap->program, it.line, next, nullptr);
      }
    } else {
      // The flow between the two motions goes through M97/M98/M99: the blocks in between are
      // not read here. A change of the tool length state is then seen on the next motion only;
      // if a tool change happened in the same stretch, their order is not known. An S word may
      // have run there too.
      if (sWord_ == SWord::kNone) sWord_ = SWord::kMaybe;
      const bool changed = cur && (cur->lengthComp != lengthComp_ || cur->hRegister != hRegister_);
      const BlockWords* own = cur ? lines_.at(cur->program, cur->line) : nullptr;
      const bool explained = changed && own && isLengthBlock(*own) && ownBlockPlacesZ(*cur, *own);
      bool toolChange = false;
      for (const InterpEvent* e : evs) toolChange = toolChange || e->kind == EventKind::kToolChange;
      if (changed && !explained && toolChange) {
        for (const InterpEvent* e : evs)
          if (e->kind == EventKind::kToolChange)
            cannot(e->program, e->line, next,
                   "the tool length offset (G43/G49) changed between two motions across a subprogram call or jump "
                   "that also holds this tool change; their order is not known");
        zMayHaveMoved(cur->program, cur->line, "G43/G49 somewhere before this tool change");
      }
      for (const InterpEvent* e : evs) handleEvent(*e, next);
      if (changed && !explained) {
        lengthComp_ = cur->lengthComp;
        hRegister_ = cur->hRegister;
        lengthProgram_ = cur->program;
        lengthLine_ = cur->line;
        refreshH();
        zMayHaveMoved(cur->program, cur->line,
                      "the tool length offset changed (G43/G49) in a block without a Z move before this motion");
      }
    }
    if (!cur) return;

    // 3. The motion's own block.
    const BlockWords* own = lines_.at(cur->program, cur->line);
    if (own && isLengthBlock(*own) && (cur->lengthComp != lengthComp_ || cur->hRegister != hRegister_ ||
                                                    !ownBlockPlacesZ(*cur, *own))) {
      if (ownBlockPlacesZ(*cur, *own)) {
        // The interpreter's start Z of this motion is where the tool stood under the H in force
        // before the block (it keeps the program position when H changes); keep that H for
        // consistent() on Z. The block's own H applies to the end of the move.
        ownBlockLengthChange_ = true;
        prevLengthComp_ = lengthComp_;
        prevHKnown_ = hKnown_;
        prevHValue_ = hValue_;
        prevLengthWhy_ = lengthWhy_;
        setLengthFromBlock(*own, cur->program);
      } else {
        lengthBlockWithoutZ(*own, cur->program);
      }
    }
    // 4. Safety net: the state V4 followed must be the interpreter's.
    if (cur->lengthComp != lengthComp_ || cur->hRegister != hRegister_) {
      cannot(cur->program, cur->line, next,
             "the tool length state (G43/G49, H) followed by the machine model differs from the interpreter's (" +
                 std::string(cur->lengthComp ? "G43 H" + std::to_string(cur->hRegister) : "G49") + ")",
             cur);
      lengthComp_ = cur->lengthComp;
      hRegister_ = cur->hRegister;
      refreshH();
      zMayHaveMoved(cur->program, cur->line, "tool length state not followed");
    }
  }

  void handleEvent(const InterpEvent& e, long long nextMotion) {
    if (e.kind == EventKind::kToolChange) toolChange(e.tool, e.program, e.line, nextMotion);
    // Stops, dwells, coolant, orient and notes do not move the machine; they are passed through
    // in MachineSimResult::events.
  }

  // H - S must equal the real gauge length of the tool in the spindle (the same rule as V7's
  // tool_length_mismatch, checked here too so a direct simulateOnMachine() caller can never get
  // "verified" with a wrong H). Checked once per (tool, H) pair when a motion first places Z
  // with that H, and reported on the line that set the H. With no known tool the motions are
  // refused anyway.
  void checkToolLength(const Motion& m, long long mi) {
    if (tool_ == 0 || hRegister_ <= 0 || !lengthComp_ || !hKnown_) return;
    if (lengthChecked_.count({tool_, hRegister_, hValue_})) return;
    lengthChecked_.insert({tool_, hRegister_, hValue_});
    auto it = in_.assemblies->find(tool_);
    if (it == in_.assemblies->end()) return;  // reported by setTool
    const double s0 = job_.toolLengthReference.offset();
    const double implied = hValue_ - s0;
    const double real = it->second.gaugeLength;
    if (std::fabs(implied - real) <= job_.lengthCheckTolerance) return;
    Issue is;
    is.kind = IssueKind::kToolLengthMismatch;
    is.severity = Severity::kError;
    is.program = lengthLine_ > 0 ? lengthProgram_ : m.program;
    is.line = lengthLine_ > 0 ? lengthLine_ : m.line;
    is.motionIndex = mi;
    is.axes = axes(q_);
    fillContext(is, &m);
    is.value = implied;
    is.limit = real;
    is.message = where(is.program, is.line) + ": H" + std::to_string(hRegister_) + " " + fmt(hValue_) +
                 (job_.toolLengthReference.kind == setup::ToolLengthReferenceKind::kTableSetter
                      ? " minus setter top Z " + fmt(s0)
                  : job_.toolLengthReference.kind == setup::ToolLengthReferenceKind::kReferenceTool
                      ? " plus reference tool length " + fmt(-s0)
                      : std::string()) +
                 " gives tool length " + fmt(implied) +
                 " mm, but T" + std::to_string(tool_) + " has gauge length " + fmt(real) + " mm (tolerance " +
                 fmt(job_.lengthCheckTolerance) + " mm)";
    addIssue(std::move(is));
  }

  void zMayHaveMoved(const std::string& program, int line, const std::string& why) {
    if (known(q_[2])) {
      q_[2] = kNaN;
      zWhy_ = where(program, line) + ": " + why + " (the control may move Z there)";
    }
  }

  // ----- tool change ---------------------------------------------------------------------------

  // M06 (InterpEvent kToolChange) loading `newTool`, before motion `nextMotion`.
  void toolChange(int newTool, const std::string& program, int line, long long nextMotion) {
    using setup::OnOffSetting;
    const OnOffSetting skipSame = skipSameTool_;
    const bool sameTool = tool_ != 0 && tool_ == newTool;  // only when the spindle tool is known
    if (sameTool && skipSame == OnOffSetting::kOn) {
      // Haas Setting 49 ON: the control ignores an M06 for the tool already in the spindle.
      // Nothing moves and the tool stays; state carries on unchanged.
      assume("Setting 49 (skip same tool change) is ON: M06 of the tool already in the spindle does not move (" +
             where(program, line) + ")");
      return;
    }
    if (!machine_.toolChangePosition) {
      cannot(program, line, nextMotion, "M06 but the machine file has no tool-change position");
      q_ = {kNaN, kNaN, kNaN};
      setTool(0, program, line, nextMotion);
      return;
    }
    const Vec3 tc = *machine_.toolChangePosition;
    if (tool_ == 0) {
      // No tool known in the spindle (no M06 before this one, or the machine model lost it
      // after an earlier "cannot verify"): there is nothing to sweep. Z goes straight up to the
      // tool-change height first (as G28 Z / G53 Z to the top of travel before the first M06).
      assume("M06 with no tool known in the spindle (" + where(program, line) +
             "): the move to the tool-change position is not checked; nothing may stand in the way of the tool "
             "left in the spindle");
    } else {
      // Z to the tool-change height with the old tool, as a rapid; then X/Y to the tool-change
      // position when the machine moves them there (Z first), also with the old tool. Both
      // legs are swept like rapids (straight and dog-leg).
      Q up = q_;
      up[2] = tc.z;
      toolChangeLeg(q_, up, program, line, nextMotion, "M06 move to the tool-change position");
      if (opt_.toolChangeXY == ToolChangeXY::kMoveToToolChangePosition) {
        Q xy = up;
        xy[0] = tc.x;
        xy[1] = tc.y;
        toolChangeLeg(up, xy, program, line, nextMotion, "M06 X/Y move to the tool-change position");
      }
    }
    if (sameTool && skipSame == OnOffSetting::kOff)
      assume("Setting 49 (skip same tool change) is OFF: M06 of the tool already in the spindle moves Z to the "
             "tool-change position (" + where(program, line) + ")");
    q_[2] = tc.z;
    switch (opt_.toolChangeXY) {
      case ToolChangeXY::kUnknown: q_[0] = q_[1] = kNaN; break;
      case ToolChangeXY::kStay: break;
      case ToolChangeXY::kMoveToToolChangePosition: q_[0] = tc.x; q_[1] = tc.y; break;
    }
    // Where the axes stand if the change happens: the carousel is checked there (with Setting 49
    // unset the change may not happen at all; then the carousel does not move).
    const Q atChange = q_;
    // Setting 49 not known: the moves above were swept in case they happen, but Z (and X/Y when
    // M06 moves them) may as well have stayed where they were, so they are unknown from here
    // (fail closed).
    if (sameTool && skipSame == OnOffSetting::kUnset)
      zMayHaveMoved(program, line, "M06 of the tool already in the spindle with Setting 49 (skip same tool change) "
                                     "not set in the machine file");
    if (sameTool && skipSame == OnOffSetting::kUnset && opt_.toolChangeXY == ToolChangeXY::kMoveToToolChangePosition)
      q_[0] = q_[1] = kNaN;
    // Stock: cut what the old tool did, refresh the mesh.
    if (rotary_) {
      replay_->toolChange(nextMotion - 1);
    } else {
      commitStock();
      refreshStockIfChanged("tool change", nextMotion - 1);
    }
    // The carousel slides in, turns and slides out with Z at the tool-change position and X/Y
    // where they now are (machine_sim.h, "Tool changer").
    checkToolChanger(program, line, nextMotion, atChange);
    setTool(newTool, program, line, nextMotion);
  }

  // One leg of the M06 move with the old tool (tool_ != 0), from `from` to `to` (machine
  // coordinates, `to` known), as a rapid: travel at the end, straight and dog-leg paths swept,
  // stock removed as by a rapid. From a position that is not fully known the leg is accepted
  // only by vertical separation (as motions from an unknown position), else it is "cannot
  // verify" on the M06 line.
  void toolChangeLeg(const Q& from, const Q& to, const std::string& program, int line, long long nextMotion,
                     const std::string& what) {
    Motion pseudo;
    pseudo.kind = MotionKind::kRapid;
    pseudo.program = program;
    pseudo.line = line;
    pseudo.tool = tool_;
    pseudo.wcs = lastWcs_;
    pseudo.localShift = lastShift_;
    boringMode_ = boringModeFor(pseudo);   // M06 stops the spindle
    limits(to, program, line, nextMotion, &pseudo);
    if (rotary_) return rotaryToolChangeLeg(from, to, program, line, nextMotion, what, pseudo);
    if (!allKnown(from)) {
      std::string why;
      if (!verticallySeparated({from, to}, why)) {
        cannot(program, line, nextMotion, what + " starts from an unknown position: " + why);
        return;
      }
      assume("an M06 move to the tool-change position from an unknown position (" + where(program, line) +
             ") is accepted only when every tool and machine body stays " + fmt(opt_.nearMissClearance) +
             " mm or more above or below everything it could reach");
      recordPath(nextMotion, PathKind::kToolChangeMove, program, line, {from, to}, {}, true);
      return;
    }
    std::vector<Seg> segs = rapidSegments(from, to);
    sweepAll(segs, true, pseudo, nextMotion, what);
    addStock(nextMotion, {from, to}, true);
    ++res_.toolChangeMoves;
    recordPath(nextMotion, PathKind::kToolChangeMove, program, line, {from, to}, segs, false);
  }

  // The spindle turns (a motion with Motion::spindleOn, or an M03/M04 block between motions)
  // with tool_ in it: an error when tool_ is the job's reference tool (a probe or indicator
  // such as a Haimer must never spin). Once per load of the tool. The pre-run check (V7) reports
  // the same by file order; this is the check on the tool the machine model actually follows,
  // through subprogram calls.
  void referenceToolTurns(const std::string& program, int line, long long motion, const Motion* m) {
    const auto& ref = job_.toolLengthReference;
    if (ref.kind != setup::ToolLengthReferenceKind::kReferenceTool || ref.referenceTool <= 0) return;
    if (tool_ != ref.referenceTool || referenceSpunReported_) return;
    referenceSpunReported_ = true;
    Issue is;
    is.kind = IssueKind::kReferenceToolInSpindle;
    is.severity = Severity::kError;
    is.program = program;
    is.line = line;
    is.motionIndex = motion;
    is.axes = axes(q_);
    fillContext(is, m);
    is.message = where(program, line) + ": the spindle turns with T" + std::to_string(tool_) +
                 " in it, but T" + std::to_string(tool_) +
                 " is the reference tool (tool_length_reference): a probe or indicator must not spin";
    addIssue(std::move(is));
  }

  void setTool(int number, const std::string& program, int line, long long nextMotion) {
    tool_ = number;
    referenceSpunReported_ = false;
    toolOk_ = false;
    bar_ = nullptr;
    if (number == 0) return;
    auto it = in_.assemblies->find(number);
    if (it == in_.assemblies->end()) {
      toolWhy_ = "T" + std::to_string(number) + " has no tool in the job";
      cannot(program, line, nextMotion, toolWhy_);
      return;
    }
    assembly_ = it->second;
    auto prof = toolProfiles(assembly_);
    if (!prof.ok()) {
      toolWhy_ = "T" + std::to_string(number) + ": " + prof.error().message;
      cannot(program, line, nextMotion, toolWhy_);
      return;
    }
    const Frame tl = toolLocal(assembly_.gaugeLength);
    hasShank_ = prof.value().shank.has_value();
    bar_ = setup::findBoringBar(job_, number);
    if (bar_) {
      assume("T" + std::to_string(number) + " is a boring bar (job boring_bars): while its spindle turns it is the "
             "circle of radius " + fmt(bar_->insertReach) + " mm the insert sweeps; with the spindle oriented (M19, "
             "G76/G77) it is the bar (diameter " + fmt(bar_->barDiameter) +
             " mm) plus the insert (a prism out to that circle) " +
             (bar_->insertDirection ? "pointing " + fmt(radToDeg(*bar_->insertDirection)) + " deg from +X toward +Y"
                                    : std::string("whose direction the job does not give (\"unset\")")) +
             "; with its spindle stopped and the insert direction not known, a contact of that circle is 'cannot "
             "verify'; motions with its spindle stopped remove no stock and are not part of V2's check");
    }
    if (rotary_) {
      if (bar_) {
        toolWhy_ = "T" + std::to_string(number) + " is a boring bar: boring bars are not modelled on machines with "
                   "rotary joints yet";
        cannot(program, line, nextMotion, toolWhy_);
        return;
      }
      if (auto st = replay_->setTool(&assembly_); !st.ok()) {
        toolWhy_ = "T" + std::to_string(number) + ": " + st.error().message;
        cannot(program, line, nextMotion, toolWhy_);
        return;
      }
      toolOk_ = true;
      return;
    }
    for (auto& w : worlds_)
      for (auto& wb : w.bodies) {
        if (wb.tool == ToolPart::kBar || wb.tool == ToolPart::kInsert) {
          if (!setBoringBody(w, wb, tl, number, program, line, nextMotion)) return;
          continue;
        }
        if (wb.tool == ToolPart::kNone) continue;
        std::vector<Vec2> p = wb.tool == ToolPart::kFlutes ? prof.value().flutes
                              : wb.tool == ToolPart::kHolder ? prof.value().holder
                              : hasShank_ ? *prof.value().shank
                                          : prof.value().flutes;  // unused (shank not swept)
        if (w.stockWorld) {
          auto e = erodeProfile(p, erosion_, opt_.stockContactTolerance);
          if (!e.ok()) {
            toolWhy_ = "T" + std::to_string(number) + " " + wb.name + " is thinner than the stock resolution allows (" +
                       fmt(erosion_) + " mm)";
            cannot(program, line, nextMotion, toolWhy_);
            return;
          }
          p = e.value();
        }
        CollisionGeometry g;
        g.kind = CollisionGeometry::Kind::kRevolved;
        g.profile = p;
        if (auto st = w.cw->setGeometry(wb.id, g); !st.ok()) {
          toolWhy_ = "T" + std::to_string(number) + " " + wb.name + ": " + st.error().message;
          cannot(program, line, nextMotion, toolWhy_);
          return;
        }
        wb.local = tl;
        wb.localBox = profileBox(p);
        wb.profile = p;
      }
    toolOk_ = true;
  }

  // Geometry of a boring bar's oriented body (kBar: the bar, revolved; kInsert: the insert prism)
  // for the tool just loaded. For any other tool the bodies stay as they are (never active).
  // Against the stock both are shrunk like the other tool bodies (tool_bodies.h erodeProfile,
  // insertMesh) by erosion_ across the spindle axis and raised by stockContactTolerance.
  bool setBoringBody(World& w, WorldBody& wb, const Frame& tl, int number, const std::string& program, int line,
                     long long nextMotion) {
    if (!bar_) return true;
    auto failTool = [&](const std::string& why) {
      toolWhy_ = "T" + std::to_string(number) + " " + wb.name + ": " + why;
      cannot(program, line, nextMotion, toolWhy_);
      return false;
    };
    const double e = w.stockWorld ? erosion_ : 0.0, up = w.stockWorld ? opt_.stockContactTolerance : 0.0;
    CollisionGeometry g;
    if (wb.tool == ToolPart::kBar) {
      g.kind = CollisionGeometry::Kind::kRevolved;
      const double rb = 0.5 * bar_->barDiameter;
      g.profile = {{rb, 0.0}, {rb, assembly_.cutter.fluteLength}};
      if (w.stockWorld) {
        auto er = erodeProfile(g.profile, erosion_, opt_.stockContactTolerance);
        if (!er.ok()) return failTool("is thinner than the stock resolution allows (" + fmt(erosion_) + " mm)");
        g.profile = er.value();
      }
    } else {
      // The insert (tool_bodies.h insertMesh), turned so local +x points along the insert
      // direction. The direction is given in program XY (workpiece link axes, which prepare()
      // checked are the program axes); it is carried into the tool frame through the link poses
      // at home (this machine only translates, so the result is the same at every pose).
      // Unknown direction: any angle (the body is never active then).
      double a = 0.0;
      if (bar_->insertDirection) {
        const auto ps = poses({0, 0, 0});
        const Vec3 dProg{std::cos(*bar_->insertDirection), std::sin(*bar_->insertDirection), 0.0};
        const Vec3 dBase = ps[static_cast<std::size_t>(wp_)].directionToParent(dProg);
        const Vec3 dSpindle = ps[static_cast<std::size_t>(spindle_)].directionToLocal(dBase);
        const Vec3 dTool = tl.directionToLocal(dSpindle);
        if (std::fabs(dTool.z) > 1e-9) return failTool("the spindle axis is not square to the program XY plane");
        a = std::atan2(dTool.y, dTool.x);
      }
      auto mesh = insertMesh(bar_->insertReach, 0.5 * bar_->insertWidth, bar_->insertHeight, e, up, a);
      if (!mesh.ok()) return failTool("is thinner than the stock resolution allows (" + fmt(erosion_) + " mm)");
      g.mesh = std::move(mesh).value();
    }
    if (auto st = w.cw->setGeometry(wb.id, g); !st.ok()) return failTool(st.error().message);
    wb.local = tl;
    if (g.kind == CollisionGeometry::Kind::kRevolved) {
      wb.localBox = profileBox(g.profile);
      wb.profile = g.profile;
    } else {
      wb.localBox = meshBox(g.mesh);
      wb.profile.clear();   // provablyFar then covers it by its box
    }
    return true;
  }

  BoringMode boringModeFor(const Motion& m) const {
    if (!bar_ || m.spindleOn) return BoringMode::kRevolved;
    return m.spindleOriented && bar_->insertDirection ? BoringMode::kOriented : BoringMode::kUnknownAngle;
  }

  // Tool bodies that stand for the tool during the current motion.
  bool active(const WorldBody& wb) const {
    switch (wb.tool) {
      case ToolPart::kShank: return hasShank_;
      case ToolPart::kFlutes: return boringMode_ != BoringMode::kOriented;
      case ToolPart::kBar:
      case ToolPart::kInsert: return boringMode_ == BoringMode::kOriented;
      default: return true;
    }
  }

  // ----- stock -------------------------------------------------------------------------------

  Vec3 tipInSetup(const Q& q) const {
    const auto p = poses(q);
    const Vec3 tip = p[static_cast<std::size_t>(spindle_)].toParent(toolLocal(assembly_.gaugeLength).origin);
    return inverse(p[static_cast<std::size_t>(wp_)]).toParent(tip) - setupOrigin_;
  }

  void addStock(long long motion, const std::vector<Q>& path, bool rapid, stock::HeightMapStock::Deviation dev = {}) {
    if (!toolOk_ || path.size() < 2) return;
    // A boring bar with its spindle stopped cuts nothing: a contact is reported as such, and
    // leaving the material in place is conservative for later motions. V2's round-tool check
    // would model the stopped insert as the full circle, so these motions are not given to it.
    if (boringMode_ != BoringMode::kRevolved) return;
    std::vector<std::pair<Vec3, Vec3>> segs;
    for (std::size_t k = 0; k + 1 < path.size(); ++k) segs.push_back({tipInSetup(path[k]), tipInSetup(path[k + 1])});
    stock_->add(motion, tool_, assembly_, segs, rapid, dev);
    ++sinceCommit_;
  }

  void commitStock() {
    if (!stock_->pending()) return;
    std::vector<V2Finding> f;
    if (auto st = stock_->commit(f); !st.ok()) {
      stockBroken("height map: " + st.error().message);
      return;
    }
    sinceCommit_ = 0;
    for (const auto& x : f) {
      const auto& motions = in_.interp->motions;
      Issue is;
      is.severity = Severity::kError;
      is.kind = x.kind == StockIssue::Kind::kRapidIntoStock     ? IssueKind::kHeightMapRapidIntoStock
                : x.kind == StockIssue::Kind::kHolderCollision ? IssueKind::kHeightMapHolderContact
                                                                : IssueKind::kHeightMapShankContact;
      is.motionIndex = x.motion;
      if (x.motion >= 0 && static_cast<std::size_t>(x.motion) < motions.size()) {
        is.program = motions[static_cast<std::size_t>(x.motion)].program;
        is.line = motions[static_cast<std::size_t>(x.motion)].line;
        is.tool = motions[static_cast<std::size_t>(x.motion)].tool;
        is.workOffset = motions[static_cast<std::size_t>(x.motion)].wcs;
      }
      is.bodies = {x.kind == StockIssue::Kind::kHolderCollision ? "holder (V2 cylinder)"
                   : x.kind == StockIssue::Kind::kShankCollision ? "shank" : "flutes",
                   "stock"};
      is.stockSnapshot = "height map (V2 second check)";
      is.message = where(is.program, is.line) + ": V2 height-map check: " + issueKindName(is.kind) +
                   (positioningMotions_.count(x.motion) ? " (positioning feed, checked as a rapid)" : "");
      // Ordered with the motion it belongs to.
      const bool reached = x.motion >= 0 && static_cast<std::size_t>(x.motion) < motionSeq_.size() &&
                           motionSeq_[static_cast<std::size_t>(x.motion)] >= 0;
      keys_.push_back(reached ? motionSeq_[static_cast<std::size_t>(x.motion)] : seq_);
      res_.issues.push_back(std::move(is));
    }
  }

  void stockBroken(const std::string& why) {
    if (stockBroken_) return;
    stockBroken_ = true;
    stockWhy_ = why;
    setupIssue("stock tracking stopped: " + why + "; later stock checks cannot verify");
  }

  // Re-export the stock mesh into every world that holds it.
  bool refreshStock(const std::string& reason, long long throughMotion) {
    if (stockBroken_) return false;
    // Nothing cut since the export that gave stockGeometry_ (e.g. ownCut's first piece right
    // after confirmStock): a new export would be the same mesh, bit for bit, with the same
    // volume and height bound. Record the refresh exactly as below (snapshot list, mesh index,
    // committed motion) and keep the geometry: worlds that hold it keep it, worlds still pending
    // upload it when queried. The collision queries see the same geometry as with a fresh export
    // and upload, so no result changes; only the rebuild of the collision world's copy is saved.
    if (stockGeometry_ && !stockGone_ && stock_->unchangedSinceExport()) {
      const double volume = stock_->reexport();
      res_.stockSnapshots.push_back({stock_->meshIndex(), throughMotion, reason, volume});
      return true;
    }
    double volume = 0.0;
    auto mesh = stock_->exportMesh(volume);
    res_.stockSnapshots.push_back({stock_->meshIndex(), throughMotion, reason, volume});
    if (!mesh.ok()) {
      if (mesh.error().code == ErrorCode::kNotFound) {
        stockGone_ = true;
        return true;
      }
      stockBroken("stock mesh: " + mesh.error().message);
      return false;
    }
    stockGone_ = false;
    auto g = std::make_shared<CollisionGeometry>();
    g->mesh = std::move(mesh).value();
    const Box3 box = bounds(g->mesh);
    stockGeometry_ = g;
    for (auto& w : worlds_)
      for (auto& wb : w.bodies)
        if (wb.role == BodyRole::kStock) {
          wb.localBox = box;
          w.stockPending = true;
        }
    // Reference path: into every world now, as before the lazy upload existed.
    if (opt_.referencePath)
      for (auto& w : worlds_)
        if (!uploadStock(w)) return false;
    return true;
  }

  // Puts the latest exported stock mesh into world w if it is not there yet. Fast path: called
  // only right before w answers a query (sweepWorld), so meshes that no query ever needs (stock
  // refreshes followed by motions far from the stock, or by another refresh) never pay for the
  // collision world's preprocessing. The queries see exactly the geometry they saw when every
  // refresh was uploaded at once, so results do not change.
  bool uploadStock(World& w) {
    if (!w.stockPending) return true;
    w.stockPending = false;
    if (!stockGeometry_) return true;
    if (opt_.stats) ++opt_.stats->stockUploads;
    for (auto& wb : w.bodies)
      if (wb.role == BodyRole::kStock)
        if (auto st = w.cw->setGeometry(wb.id, *stockGeometry_); !st.ok()) {
          stockBroken("stock mesh into the collision world: " + st.error().message);
          return false;
        }
    return true;
  }

  void refreshStockIfChanged(const std::string& reason, long long throughMotion) {
    if (stockBroken_) return;
    auto v = stock_->volume();
    if (!v.ok()) {
      stockBroken(v.error().message);
      return;
    }
    if (std::fabs(v.value() - stock_->meshVolume()) > 1e-9 || stock_->committedThrough() != stock_->meshThrough()) {
      if (std::fabs(v.value() - stock_->meshVolume()) > 1e-9) refreshStock(reason, throughMotion);
    }
  }

  std::string stockLabel() const {
    return "stock mesh " + std::to_string(stock_->meshIndex()) +
           (stock_->meshThrough() < 0 ? " (uncut)" : " (cut through motion " + std::to_string(stock_->meshThrough()) + ")");
  }

  // ----- motion --------------------------------------------------------------------------------

  // Machine coordinate of axis a for program value p in the motion's work offset.
  // `offset` is the motion's effective offset (offsetOf); NaN on an axis whose work offset value
  // is not known (G10 on an offset the job does not give).
  bool machineOf(int a, double p, Vec3 offset, double& out, std::string& why) const {
    if (!known(p)) {
      why = std::string("the interpreter does not know the ") + kAxisName[a] + " position";
      return false;
    }
    if (!known(comp(offset, a))) {
      auto w = woWhy_.find(curWcs_);
      why = curWcs_ + " " + kAxisName[a] + " is not known (" + (w == woWhy_.end() ? std::string("?") : w->second) + ")";
      return false;
    }
    out = p + comp(offset, a);
    if (a == 2 && lengthComp_) {
      if (!hKnown_) {
        why = "tool length offset unknown (" + lengthWhy_ + ")";
        return false;
      }
      out += hValue_;
      usedH_ = true;
    }
    return true;
  }

  // Interpreter start point agrees with the machine on axis a.
  bool consistent(int a, const Motion& m, Vec3 offset, std::string& why) const {
    double mq;
    if (!known(q_[a])) {
      why = std::string(kAxisName[a]) + " machine position unknown" + (a == 2 && !zWhy_.empty() ? " (" + zWhy_ + ")" : "");
      return false;
    }
    if (a == 2 && ownBlockLengthChange_) {
      // G43 H / G49 in this block with a G91 Z word: the start Z is mapped with the H in force
      // before the block (see between(), step 3). The end is mapped with the new H by machineOf,
      // so the move is the increment plus the change of H, as the control moves it.
      if (!known(m.from.z)) {
        why = "the interpreter does not know the Z position";
        return false;
      }
      if (!known(offset.z)) return machineOf(a, m.from.z, offset, mq, why);  // reports the unknown offset
      if (prevLengthComp_ && !prevHKnown_) {
        why = "tool length offset before this block unknown (" + prevLengthWhy_ + ")";
        return false;
      }
      mq = m.from.z + offset.z + (prevLengthComp_ ? prevHValue_ : 0.0);
    } else if (!machineOf(a, comp(m.from, a), offset, mq, why)) {
      return false;
    }
    if (std::fabs(mq - q_[a]) > kSyncTol) {
      why = std::string("the interpreter's ") + kAxisName[a] + " start (" + fmt(comp(m.from, a)) +
            ") is not where the machine is (machine " + kAxisName[a] + fmt(q_[a]) +
            ", program " + fmt(q_[a] - (mq - comp(m.from, a))) + ")";
      return false;
    }
    return true;
  }

  std::vector<Seg> rapidSegments(const Q& a, const Q& b) const {
    std::vector<Seg> segs{{a, b, 0.0, {}}};
    // Dog-leg: every axis at its own rapid rate, all starting together.
    std::array<double, 3> t{};
    bool ok = true;
    int moving = 0;
    for (int k = 0; k < 3; ++k) {
      const double d = std::fabs(b[k] - a[k]);
      if (d <= 1e-12) continue;
      ++moving;
      if (!(rapidRate_[k] > 0)) ok = false;
      t[k] = d / rapidRate_[k];
    }
    if (!ok || moving < 2) return segs;
    std::vector<double> times;
    for (int k = 0; k < 3; ++k)
      if (t[k] > 0) times.push_back(t[k]);
    std::sort(times.begin(), times.end());
    times.erase(std::unique(times.begin(), times.end(), [](double x, double y) { return std::fabs(x - y) <= 1e-15; }),
                times.end());
    if (times.size() < 2) return segs;  // all axes arrive together: the straight line
    Q prev = a;
    for (double T : times) {
      Q p;
      for (int k = 0; k < 3; ++k) {
        const double d = b[k] - a[k];
        const double s = std::fabs(d) <= 1e-12 ? 0.0 : std::min(std::fabs(d), rapidRate_[k] * T);
        p[k] = a[k] + (d < 0 ? -s : s);
      }
      if (T == times.back()) p = b;
      segs.push_back({prev, p, 0.0, {}});
      prev = p;
    }
    return segs;
  }

  // Chords of an arc motion in machine coordinates (the motion is already consistent).
  // `extremes` (optional): the points of the arc itself (not its chords) at every multiple of
  // 90 deg strictly inside the sweep, where a plane axis reaches its extreme: the chords lie
  // inside the arc, so travel is checked there too (an arc can bulge up to the chord deviation
  // past its chord vertices).
  //
  // `stockDev` (optional): a bound on the distance, at the same parameter, between a point of a
  // chord and the arc's point, for the height map's cut (StockTracker::add). For review: with
  // P(a) = r(a) (cos a, sin a) in the plane, r linear in the angle, the chord from P(ak) to
  // P(ak + D) (D = sweep / n) and S(t) = P(ak + t D), the error E = S - chord vanishes at t = 0
  // and 1, so |E(t)| <= t (1 - t) / 2 * max |S''| <= max |S''| / 8 (Green's function of
  // -d^2/dt^2, nonnegative, integral t (1 - t) / 2). S'' = D^2 P'' and
  // |P''| = |2 r' u' + r u''| <= 2 |r1 - r0| / |sweep| + max(r0, r1) (|u'| = |u''| = 1, r'' = 0).
  // The helical axis is linear in the parameter on both. Vertices are rounded (cos, sin: errors
  // of order 1e-13 mm): + 1e-9 mm. The machine's linear axes only translate (3-axis path), so the
  // bound holds for the tool tip in the setup frame too.
  bool arcChords(const Motion& m, Vec3 offset, std::vector<Q>& pts, double& extra, std::string& why,
                 std::vector<Q>* extremes = nullptr, double* stockDev = nullptr) const {
    auto split = [&](Vec3 p, double& u, double& v, double& w) {
      switch (m.plane) {
        case Plane::kXY: u = p.x; v = p.y; w = p.z; break;
        case Plane::kXZ: u = p.z; v = p.x; w = p.y; break;
        case Plane::kYZ: u = p.y; v = p.z; w = p.x; break;
      }
    };
    auto join = [&](double u, double v, double w) {
      switch (m.plane) {
        case Plane::kXY: return Vec3{u, v, w};
        case Plane::kXZ: return Vec3{v, w, u};
        case Plane::kYZ: return Vec3{w, u, v};
      }
      return Vec3{u, v, w};
    };
    double su, sv, sw, eu, ev, ew, cu, cv, cw;
    split(m.from, su, sv, sw);
    split(m.to, eu, ev, ew);
    split(m.center, cu, cv, cw);
    (void)cw;
    const double r0 = std::hypot(su - cu, sv - cv), r1 = std::hypot(eu - cu, ev - cv);
    if (!(r0 > 1e-9) || !std::isfinite(r0) || !std::isfinite(r1)) {
      why = "degenerate arc";
      return false;
    }
    const double a0 = std::atan2(sv - cv, su - cu), a1 = std::atan2(ev - cv, eu - cu);
    double sweep = a1 - a0;
    if (m.ccw) {
      while (sweep <= 1e-12) sweep += kTwoPi;
    } else {
      while (sweep >= -1e-12) sweep -= kTwoPi;
    }
    const double R = std::max(r0, r1);
    const double e = std::max(opt_.maxChordDeviation, 1e-6);
    const double phi = std::sqrt(8.0 * e / R);
    const int n = std::max(1, static_cast<int>(std::ceil(std::fabs(sweep) / phi)));
    if (n > 1000000) {
      why = "arc needs more than 10^6 chords";
      return false;
    }
    extra = e + std::fabs(r0 - r1);
    if (stockDev) {
      const double D = std::fabs(sweep) / n;
      *stockDev = D * D * (R + 2.0 * std::fabs(r1 - r0) / std::fabs(sweep)) / 8.0 + 1e-9;
    }
    // Uncommanded helical axis stays where the machine is (handled by caller via `fixedW`).
    for (int k = 0; k <= n; ++k) {
      const double s = static_cast<double>(k) / n;
      const double ang = a0 + sweep * s, r = r0 + (r1 - r0) * s;
      Vec3 p = join(cu + r * std::cos(ang), cv + r * std::sin(ang), sw + (ew - sw) * s);
      if (k == n) p = m.to;
      Q q;
      for (int a = 0; a < 3; ++a)
        if (!machineOf(a, comp(p, a), offset, q[a], why)) return false;
      pts.push_back(q);
    }
    if (extremes) {
      const double quarter = kTwoPi / 4.0;
      const double lo = std::min(a0, a0 + sweep), hi = std::max(a0, a0 + sweep);
      for (double ang = std::ceil(lo / quarter) * quarter; ang < hi; ang += quarter) {
        if (ang <= lo) continue;
        const double s = (ang - a0) / sweep;
        const double r = r0 + (r1 - r0) * s;
        const Vec3 p = join(cu + r * std::cos(ang), cv + r * std::sin(ang), sw + (ew - sw) * s);
        Q q;
        for (int a = 0; a < 3; ++a)
          if (!machineOf(a, comp(p, a), offset, q[a], why)) return false;
        extremes->push_back(q);
      }
    }
    return true;
  }

  void limits(const Q& q, const std::string& program, int line, long long motion, const Motion* m) {
    for (int a = 0; a < 3; ++a) {
      if (!known(q[a])) continue;
      if (q[a] < jointMin_[a] - kLimitTol || q[a] > jointMax_[a] + kLimitTol) {
        Issue is;
        is.kind = IssueKind::kAxisOverTravel;
        is.severity = Severity::kError;
        is.program = program;
        is.line = line;
        is.motionIndex = motion;
        is.axis = kAxisName[a];
        is.value = q[a];
        is.limit = q[a] < jointMin_[a] ? jointMin_[a] : jointMax_[a];
        is.axes = axes(q);
        fillContext(is, m);
        is.message = where(program, line) + ": " + kAxisName[a] + " over-travel: machine " + kAxisName[a] +
                     fmt(q[a]) + " is past the " + (q[a] < jointMin_[a] ? "minimum " : "maximum ") + fmt(is.limit);
        addIssue(std::move(is));
      }
    }
  }

  void feedLimits(const std::vector<Q>& path, double feed, const Motion& m, long long motion) {
    std::array<bool, 3> reported{};
    for (std::size_t k = 0; k + 1 < path.size(); ++k) {
      if (!allKnown(path[k]) || !allKnown(path[k + 1])) continue;   // from an unknown position
      double len = 0;
      for (int a = 0; a < 3; ++a) len += (path[k + 1][a] - path[k][a]) * (path[k + 1][a] - path[k][a]);
      len = std::sqrt(len);
      if (len <= 1e-12) continue;
      for (int a = 0; a < 3; ++a) {
        if (reported[a] || !(maxFeed_[a] > 0)) continue;
        const double v = feed * std::fabs(path[k + 1][a] - path[k][a]) / len;
        if (v > maxFeed_[a] * (1 + 1e-12)) {
          reported[a] = true;
          Issue is;
          is.kind = IssueKind::kFeedOverLimit;
          is.severity = Severity::kWarning;
          is.program = m.program;
          is.line = m.line;
          is.motionIndex = motion;
          is.axis = kAxisName[a];
          is.value = v;
          is.limit = maxFeed_[a];
          is.axes = axes(path[k]);
          fillContext(is, &m);
          is.message = where(m.program, m.line) + ": " + kAxisName[a] + " feed " + fmt(v) + " mm/min exceeds max_feed " +
                       fmt(maxFeed_[a]) + " (the control limits it)";
          addIssue(std::move(is));
        }
      }
    }
  }

  // Feed moves: joint feed limits (warning) and the spindle (stopped, or at S0 / no S: see
  // kSpindleOffFeed). Run on every simulated feed move, those accepted by vertical separation
  // from an unknown position included (their joint feeds are not known: nothing to compare).
  void feedChecks(const Motion& m, const std::vector<Q>& path, long long mi) {
    if (m.kind != MotionKind::kLinear && m.kind != MotionKind::kArc) return;
    feedLimits(path, m.feed, m, mi);
    if (!m.spindleOn) {
      Issue is;
      is.kind = IssueKind::kSpindleOffFeed;
      is.severity = Severity::kError;
      is.program = m.program;
      is.line = m.line;
      is.motionIndex = mi;
      is.axes = axes(q_);
      fillContext(is, &m);
      is.message = where(m.program, m.line) + ": feed move with the spindle stopped";
      addIssue(std::move(is));
    } else if (!(m.spindleRpm > 0)) {
      // M03/M04 with speed 0: after an S0 the spindle does not turn (error); with no S word
      // since program start the speed is whatever the last program left (cannot verify).
      if (sWord_ == SWord::kSeen) {
        Issue is;
        is.kind = IssueKind::kSpindleOffFeed;
        is.severity = Severity::kError;
        is.program = m.program;
        is.line = m.line;
        is.motionIndex = mi;
        is.axes = axes(q_);
        fillContext(is, &m);
        is.message = where(m.program, m.line) + ": feed move with spindle speed S" + fmt(m.spindleRpm) +
                     ": the spindle does not turn";
        addIssue(std::move(is));
      } else {
        cannot(m.program, m.line, mi,
               sWord_ == SWord::kNone
                   ? "feed move with the spindle started but no S word since program start: the speed is whatever "
                     "the last program left"
                   : "feed move with spindle speed 0 or unknown: no S word was seen before this point, and the "
                     "blocks run through M97/M98/M99 calls are not followed for S",
               &m);
      }
    }
  }

  void motion(const Motion& m, long long mi) {
    motionSeq_[static_cast<std::size_t>(mi)] = seq_;
    lastWcs_ = m.wcs;
    lastShift_ = m.localShift;
    curWcs_ = m.wcs;
    usedH_ = false;
    auto fail = [&](const std::string& why) { cannot(m.program, m.line, mi, why, &m); };
    // Rotary machines: whatever happens to this motion, the rotary joints end where the
    // interpreter says (see rotaryEnd).
    std::optional<RotaryAdvance> advance;
    if (rotary_) advance.emplace(this, rotaryEnd(m));
    // Axis words of the motion's own block (an axis the block does not name does not move).
    const BlockWords* b = lines_.at(m.program, m.line);
    if (!b) return fail("the block of this motion cannot be read back from the program text");
    if (b->get('S') || m.spindleRpm > 0) sWord_ = SWord::kSeen;
    const bool cmd[3] = {b->get('X').has_value(), b->get('Y').has_value(), b->get('Z').has_value()};
    const bool incremental = m.incremental;
    if (tool_ == 0 && rotary_ && rotaryTurns(m)) return fail("no tool is known in the spindle (no M06 before this motion)");
    if (tool_ == 0) {
      // "G91 G28 Z0." or "G53 Z<top of travel>" before the first M06 (a common program start):
      // the spindle goes straight up to machine Z home with whatever tool is in it. Accepted
      // with a stated assumption; every other motion without a known tool cannot be verified.
      const bool zHome = m.g28Block && incremental && cmd[2] && *b->get('Z') == 0.0 && !cmd[0] && !cmd[1];
      const bool zTop = m.machineCoords && known(m.machineTo.z) && !known(m.machineTo.x) && !known(m.machineTo.y) &&
                        m.machineTo.z >= jointMax_[2] - kLimitTol && m.machineTo.z <= jointMax_[2] + kLimitTol;
      if ((zHome && (m.kind == MotionKind::kHome || m.kind == MotionKind::kRapid)) || zTop) {
        if (m.kind == MotionKind::kHome || zTop) {
          q_[2] = zTop ? m.machineTo.z : 0.0;
          assume("a Z-only G28 / G53 retract to the top of Z travel before the first M06 moves an unknown tool "
                 "straight up; nothing may hang over the tool at program start");
          recordPath(mi, zTop ? PathKind::kMachineCoordinates : PathKind::kHome, m.program, m.line,
                     {{kNaN, kNaN, kNaN}, q_}, {}, true);
        }
        ++res_.simulatedMotions;
        return;
      }
      return fail("no tool is known in the spindle (no M06 before this motion)");
    }
    if (m.tool != tool_)
      return fail("the interpreter has T" + std::to_string(m.tool) + " in the spindle, the machine model T" +
                  std::to_string(tool_));
    if (m.spindleOn) referenceToolTurns(m.program, m.line, mi, &m);
    if (!toolOk_) return fail(toolWhy_);
    boringMode_ = boringModeFor(m);
    Vec3 off;
    std::string why;
    if (!offsetOf(m, off, why)) return fail(why);

    // Machine path (joint space) and whether it is a rapid.
    std::vector<Q> path{q_};
    std::vector<Q> arcExtremes;               // arcs: axis extremes of the arc itself (travel only)
    std::vector<std::vector<Q>> extraPaths;   // other paths the control may take (swept too)
    bool rapid = m.kind == MotionKind::kRapid || m.kind == MotionKind::kHome;
    double extra = 0.0;
    stock::HeightMapStock::Deviation stockDev;  // arcs: chord bound for the height map (arcChords)
    PathKind kind = m.kind == MotionKind::kArc ? PathKind::kArc : m.kind == MotionKind::kLinear ? PathKind::kFeed
                                                                                                 : PathKind::kRapid;
    if (m.machineCoords) {
      // G53: machine coordinates, tool length offset not applied; an axis without a word stays.
      // The interpreter refuses G53 Z while G43 is active (unless the machine file says G53 ignores
      // the offset, which is this rule) and G53 in G91 or in a cycle.
      if (m.kind != MotionKind::kRapid) return fail("G53 that is not a rapid");
      Q to = q_;
      const double mt[3] = {m.machineTo.x, m.machineTo.y, m.machineTo.z};
      for (int a = 0; a < 3; ++a)
        if (known(mt[a])) to[a] = mt[a];
      path.push_back(to);
      kind = PathKind::kMachineCoordinates;
      assume("G53 moves are rapids to the given machine coordinates (no tool length offset), straight and dog-leg "
             "paths both swept");
    } else if (m.g28Block) {
      kind = PathKind::kHome;
      if (!cmd[0] && !cmd[1] && !cmd[2]) {
        // G28 without axis words: every axis straight to machine zero [WB p.47]. The order in
        // which the axes move is not confirmed, so Z-first is swept too (stated).
        if (m.kind != MotionKind::kHome) return fail("unexpected motion in a G28 block without axis words");
        Q home{0.0, 0.0, 0.0};
        path.push_back(home);
        extraPaths.push_back({q_, Q{q_[0], q_[1], 0.0}, home});
        assume("G28 without axis words moves X, Y and Z to machine zero together (straight and dog-leg paths), or Z "
               "first: all three paths are swept");
      } else {
        if (m.kind == MotionKind::kRapid && g28ViaDone_) return fail("unexpected second G28 intermediate motion");
        // Intermediate point.
        Q via = q_;
        for (int a = 0; a < 3; ++a) {
          if (!cmd[a]) continue;
          const double word = *b->get(kAxisName[a][0]);
          if (incremental && word == 0.0) continue;  // G91 X0: through the current position
          if (incremental && !consistent(a, m, off, why)) return fail(why);
          const double viaProg = m.kind == MotionKind::kHome ? comp(m.from, a) : comp(m.to, a);
          if (!machineOf(a, viaProg, off, via[a], why)) return fail(why);
        }
        if (m.kind == MotionKind::kRapid) {
          g28ViaDone_ = true;
          path.push_back(via);
        } else {
          if (!g28ViaDone_ && via != q_) path.push_back(via);
          Q home = via;
          for (int a = 0; a < 3; ++a)
            if (cmd[a]) home[a] = 0.0;
          path.push_back(home);
          g28ViaDone_ = false;
        }
      }
    } else if (m.kind == MotionKind::kHome) {
      return fail("home motion outside a G28 block");
    } else if (m.kind == MotionKind::kArc) {
      int u = 0, v = 1, wax = 2;
      if (m.plane == Plane::kXZ) { u = 2; v = 0; wax = 1; }
      if (m.plane == Plane::kYZ) { u = 1; v = 2; wax = 0; }
      if (!consistent(u, m, off, why) || !consistent(v, m, off, why)) return fail(why);
      if ((cmd[wax] && incremental) || m.cutterComp)
        if (!consistent(wax, m, off, why)) return fail(why);
      std::vector<Q> pts;
      const bool helixKnown = cmd[wax] || consistent(wax, m, off, why);
      double chordDev = 0.0;
      if (!arcChords(m, off, pts, extra, why, &arcExtremes, &chordDev)) return fail(why);
      // In the XY plane the chord's Z is exact (linear on both); in XZ / YZ the deviation is in
      // a plane that contains Z, so it counts both across and up or down. The chord vertices
      // are on the arc (endsOnPath).
      stockDev = {chordDev, m.plane == Plane::kXY ? 0.0 : chordDev, true};
      if (!helixKnown) {
        // Uncommanded helical axis that the interpreter has elsewhere: it stays on the machine.
        if (!known(q_[wax])) return fail(std::string(kAxisName[wax]) + " machine position unknown on an arc");
        for (auto& p : pts) p[wax] = q_[wax];
        for (auto& p : arcExtremes) p[wax] = q_[wax];
      }
      path = pts;
      rapid = false;
    } else {
      const bool all = m.fromCycle || m.cutterComp;
      Q to = q_;
      for (int a = 0; a < 3; ++a) {
        const bool dep = all || (cmd[a] && incremental);
        if (dep && !consistent(a, m, off, why)) return fail((m.fromCycle ? "canned cycle: " : m.cutterComp ? "cutter compensation: " : "G91: ") + why);
        if (all || cmd[a])
          if (!machineOf(a, comp(m.to, a), off, to[a], why)) return fail(why);
      }
      path.push_back(to);
    }
    if (usedH_) checkToolLength(m, mi);
    if (rotary_) return rotaryMotion(m, mi, path, extraPaths, arcExtremes, rapid, extra, kind);

    // Unknown start or end positions: vertical separation or cannot verify.
    bool unknownPos = false;
    for (const auto& p : path) unknownPos = unknownPos || !allKnown(p);
    for (const auto& ep : extraPaths)
      for (const auto& p : ep) unknownPos = unknownPos || !allKnown(p);
    // Travel at every path point; the start is skipped when the previous motion's end checked it.
    for (std::size_t k = 0; k < path.size(); ++k) {
      if (k == 0 && path.size() > 1 && path[0] == lastLimitCheck_) continue;
      limits(path[k], m.program, m.line, mi, &m);
    }
    for (const auto& ep : extraPaths)
      for (std::size_t k = 1; k + 1 < ep.size(); ++k) limits(ep[k], m.program, m.line, mi, &m);
    for (const auto& p : arcExtremes) limits(p, m.program, m.line, mi, &m);
    lastLimitCheck_ = path.back();
    if (unknownPos) {
      std::vector<Q> all = path;
      for (const auto& ep : extraPaths) all.insert(all.end(), ep.begin(), ep.end());
      if (!verticallySeparated(all, why)) return fail(why);
      assume("motions from an unknown X/Y position are accepted only when every tool and machine body stays " +
             fmt(opt_.nearMissClearance) + " mm or more above or below everything it could reach");
      feedChecks(m, path, mi);
      recordPath(mi, kind, m.program, m.line, path, {}, true);
      q_ = path.back();
      ++res_.simulatedMotions;
      return;
    }

    feedChecks(m, path, mi);

    std::vector<Seg> segs;
    for (std::size_t k = 0; k + 1 < path.size(); ++k) {
      if (rapid) {
        for (auto& sg : rapidSegments(path[k], path[k + 1])) segs.push_back(sg);
      } else {
        segs.push_back({path[k], path[k + 1], extra, stockDev});
      }
    }
    for (const auto& ep : extraPaths)
      for (std::size_t k = 0; k + 1 < ep.size(); ++k) segs.push_back({ep[k], ep[k + 1], 0.0, {}});
    if (path.size() == 1) segs.push_back({q_, q_, extra, stockDev});
    // Positioning feed: the path stays the programmed straight line (or arc), segs above, but
    // for the stock it is a rapid: flutes entering stock are kRapidIntoStock, no own-cut
    // re-check of the shank/holder, and V2 sees it as a rapid (its second check reports a
    // rapid into stock; it removes what it reports, as for every rapid).
    const bool positioning = !rapid && positioningMove(m);
    std::string note;
    if (positioning) {
      note = "positioning feed: F" + fmt(m.feed) + " mm/min is at or above shop_rules.positioning_feed " +
             fmt(*setup_.machine.shopRules.positioningFeed) + " mm/min, so the move is checked as a rapid";
      positioningMotions_.insert(mi);
    }
    sweepAll(segs, rapid || positioning, m, mi, note);
    recordPath(mi, kind, m.program, m.line, path, segs, false, extraPaths);
    addStock(mi, path, rapid || positioning, stockDev);
    q_ = path.back();
    ++res_.simulatedMotions;
    if (sinceCommit_ >= opt_.stockCommitMotions) {
      commitStock();
      if (!stockBroken_) {
        auto v = stock_->volume();
        if (v.ok() && stock_->meshVolume() - v.value() >= opt_.stockRefreshVolume) refreshStock("volume", mi);
      }
    }
  }

  // ----- rotary machines (see "Rotary axes" in machine_sim.h; contacts and stock: rotary_replay.h)

  // The control's rotary behaviour must be what the program was interpreted with, the work
  // offsets' rotary pose must be given, and the start joints come from initialRotary.
  bool prepareRotary(const std::vector<std::string>& addresses) {
    const auto& io = *in_.interpOptions;
    std::string machineAxes, interpAxes;
    for (const auto& a : addresses) machineAxes += a;
    std::string sorted = machineAxes;
    std::sort(sorted.begin(), sorted.end());
    for (const auto& [a, o] : io.rotaryAxes) interpAxes += a;
    if (sorted != interpAxes) {
      setupIssue("the machine's rotary axes (" + machineAxes + ") are not the rotary axes the program was interpreted "
                 "with (" + (interpAxes.empty() ? std::string("none") : interpAxes) + ")");
      return false;
    }
    for (const auto& a : addresses) {
      RotaryAxisBehaviour sim;
      if (auto it = opt_.rotaryAxes.find(a); it != opt_.rotaryAxes.end()) sim = it->second;
      const RotaryAxisOptions& ip = io.rotaryAxes.at(a);
      if (sim.interpolation != ip.interpolation || sim.wrap != ip.wrap) {
        setupIssue("the machine simulator's options for rotary axis " + a +
                   " (interpolation, wrap) differ from the interpreter's: both must come from the same machine file");
        return false;
      }
    }
    if (opt_.rapidPath != io.rapidPath) {
      setupIssue("the machine simulator's rapid path option differs from the interpreter's: both must come from the "
                 "same machine file");
      return false;
    }
    for (const auto& a : addresses) {
      auto it = opt_.workOffsetPose.find(a);
      if (it == opt_.workOffsetPose.end() || !std::isfinite(it->second) || std::fabs(it->second) > kDetTrigMaxArg) {
        setupIssue("the rotary position at which the work offsets were measured is not given for " + a +
                   " (work_offset_pose unset): where the part sits on the table is not known");
        return false;
      }
    }
    for (const auto& a : addresses) {
      partPoseRot_[a] = 0.0;   // machine geometry checks at the home pose; part zero uses workOffsetPose
      auto it = opt_.initialRotary.find(a);
      rot_[a] = it != opt_.initialRotary.end() && std::isfinite(it->second) ? it->second : kNaN;
      lastRotaryLimit_[a] = kNaN;
    }
    // The interpreter resolves the first words of continuous axes from its own start: it must be
    // the machine's (both from the same machine state), or be absent (that axis starts unknown there).
    for (const auto& a : addresses) {
      auto it = io.rotaryStart.find(a);
      if (it == io.rotaryStart.end()) continue;
      if (!known(rot_.at(a)) || !(std::fabs(it->second - rot_.at(a)) <= 1e-9)) {
        setupIssue("the interpreter's start position of rotary axis " + a +
                   " differs from the machine simulator's initial rotary position: both must describe the same "
                   "machine state");
        return false;
      }
    }
    std::string start;
    for (const auto& [a, v] : rot_)
      if (known(v)) start += " " + a + fmt(radToDeg(v));
    if (!start.empty()) assume("the rotary axes start at" + start + " deg (given)");
    std::string pose;
    for (const auto& a : addresses) pose += " " + a + fmt(radToDeg(opt_.workOffsetPose.at(a)));
    assume("the work offsets were measured with the rotary axes at" + pose +
           " deg; X/Y/Z words are machine-axis positions relative to the work offset (joint mode: no dynamic work "
           "offset, no TCPC)");
    assume("rotary words are joint positions; how absolute words turn each axis, how feed moves interpolate it and "
           "the path of a rapid that turns it with other axes come from the machine's rotary options");
    assume("every motion on this machine is checked with the posed bodies (sampled with a proven displacement bound "
           "while a rotary axis turns)");
    return true;
  }

  // Sets rot_ when the motion is left, whatever the outcome (the control moved the joints).
  struct RotaryAdvance {
    Simulator* sim;
    JointValues to;
    RotaryAdvance(Simulator* s, JointValues t) : sim(s), to(std::move(t)) {}
    ~RotaryAdvance() { sim->rot_ = to; }
  };

  // Rotary joints after motion m: the interpreter's value where it has one; unknown where the
  // block names the axis and the interpreter does not know the result; else unchanged.
  JointValues rotaryEnd(const Motion& m) const {
    JointValues out = rot_;
    for (auto& [a, v] : out) {
      auto it = m.rotaryTo.find(a);
      if (it != m.rotaryTo.end() && known(it->second)) v = it->second;
      else if (m.rotaryWords.find(a) != std::string::npos) v = kNaN;
    }
    return out;
  }

  // The motion turns a rotary joint (or names one, or establishes one).
  bool rotaryTurns(const Motion& m) const {
    for (const auto& [a, v] : rot_) {
      (void)v;
      const double f = m.rotaryFrom.count(a) ? m.rotaryFrom.at(a) : kNaN;
      const double t = m.rotaryTo.count(a) ? m.rotaryTo.at(a) : kNaN;
      if (m.rotaryWords.find(a) != std::string::npos) return true;
      if (known(f) != known(t) || (known(f) && f != t)) return true;
    }
    return false;
  }

  // Joint path ends of the rotary joints for motion m, from the machine's state and the
  // interpreter's target. False with the reason when the path cannot be placed.
  bool resolveRotary(const Motion& m, JointValues& from, JointValues& to, std::string& why) const {
    for (const auto& [a, cur] : rot_) {
      const double f = m.rotaryFrom.count(a) ? m.rotaryFrom.at(a) : kNaN;
      const double t = m.rotaryTo.count(a) ? m.rotaryTo.at(a) : kNaN;
      const bool word = m.rotaryWords.find(a) != std::string::npos;
      if (!m.rotaryFrom.count(a) || !m.rotaryTo.count(a)) {
        why = "the interpreter reports no " + a + " position (its rotary axes are not the machine's)";
        return false;
      }
      if (!known(cur)) {
        why = "the " + a + " position at the start of this motion is not known (no absolute " + a +
              " word before it and no initial rotary position given): where the table and everything on it stand "
              "cannot be placed";
        return false;
      }
      if (known(f) && std::fabs(f - cur) > 1e-9) {
        why = "the interpreter's " + a + " start (" + fmt(radToDeg(f)) + " deg) is not where the machine is (" +
              fmt(radToDeg(cur)) + " deg)";
        return false;
      }
      from[a] = cur;
      if (!known(t)) {
        if (word) {
          why = "the " + a + " target of this block is not known (an incremental word from an unknown position)";
          return false;
        }
        to[a] = cur;
        continue;
      }
      if (!known(f) && word) {
        // The interpreter placed the word without a start; only words that are joint values
        // whatever the start (limited axes, unwound) can be used.
        const auto& o = in_.interpOptions->rotaryAxes.at(a);
        if (m.incremental || (o.wrap != RotaryWrap::kNotContinuous && o.wrap != RotaryWrap::kUnwound)) {
          why = "the " + a + " word was resolved by the interpreter without a start position, and with this axis's "
                "wrap rule the joint target depends on it";
          return false;
        }
      }
      to[a] = t;
    }
    return true;
  }

  // Travel of the rotary joints: the joint path is monotone, so its ends decide.
  void rotaryLimits(const JointValues& from, const JointValues& to, const Q& q, const Motion& m, long long mi) {
    for (const JointValues* side : {&from, &to}) {
      for (const auto& [a, v] : *side) {
        if (side == &from && lastRotaryLimit_.count(a) && lastRotaryLimit_.at(a) == v) continue;
        const Joint& j = kin_->link(static_cast<std::size_t>(kin_->linkOfAddress(a))).joint;
        if (j.continuous || (v >= j.min - kLimitTol && v <= j.max + kLimitTol)) continue;
        const bool over = v > j.max;
        Issue is;
        is.kind = IssueKind::kAxisOverTravel;
        is.severity = Severity::kError;
        is.program = m.program;
        is.line = m.line;
        is.motionIndex = mi;
        is.axis = a;
        is.value = v;
        is.limit = over ? j.max : j.min;
        is.axes = {{"X", q[0]}, {"Y", q[1]}, {"Z", q[2]}};
        for (const auto& [b, w] : *side) is.axes.push_back({b, w});
        fillContext(is, &m);
        is.message = where(m.program, m.line) + ": " + a + " over-travel: " + a + " " + fmt(radToDeg(v)) +
                     " deg is past the " + (over ? "maximum " : "minimum ") + fmt(radToDeg(is.limit)) + " deg";
        addIssue(std::move(is));
      }
    }
    lastRotaryLimit_ = to;
  }

  // Issues from the replay: program, line, motion, context.
  void addReplayIssues(std::vector<Issue>& issues, const Motion& m, long long mi) {
    for (auto& is : issues) {
      is.program = m.program;
      is.line = m.line;
      is.motionIndex = mi;
      fillContext(is, &m);
      if (is.axes.empty()) is.axes = axes(q_);
      is.message = where(m.program, m.line) + ": " + is.message + " (" + m.wcs +
                   (is.lengthOffset >= 0 ? ", H" + std::to_string(is.lengthOffset) + "=" + fmt(is.lengthOffsetValue)
                                         : ", no H") +
                   ", T" + std::to_string(tool_) + ")";
      addIssue(std::move(is));
    }
  }

  // Swept path of a motion that turns a rotary joint: the planned joint paths (the first is the
  // main polyline, the others alternates), X/Y/Z and rotary values at every vertex.
  void recordRotaryPath(long long mi, PathKind kind, const Motion& m, const std::vector<std::vector<JointLeg>>& paths) {
    SweptPath p;
    p.motionIndex = mi;
    p.kind = kind;
    p.program = m.program;
    p.line = m.line;
    p.tool = tool_;
    auto xyz = [](const JointValues& q) { return Vec3{q.at("X"), q.at("Y"), q.at("Z")}; };
    auto rot = [](const JointValues& q) {
      std::map<std::string, double> r;
      for (const auto& [a, v] : q)
        if (a != "X" && a != "Y" && a != "Z") r[a] = v;
      return r;
    };
    for (std::size_t i = 0; i < paths.size(); ++i) {
      if (paths[i].empty()) continue;
      std::vector<Vec3> line{xyz(paths[i].front().from)};
      for (const auto& leg : paths[i]) line.push_back(xyz(leg.to));
      if (i == 0) {
        p.joints = line;
        p.rotary.push_back(rot(paths[i].front().from));
        for (const auto& leg : paths[i]) p.rotary.push_back(rot(leg.to));
      } else {
        p.alternates.push_back(line);
      }
    }
    if (opt_.sweptPathSink) opt_.sweptPathSink(std::move(p));
    else res_.sweptPaths.push_back(std::move(p));
  }

  // The rest of motion() on a rotary machine (path, travel of X/Y/Z, tool length done).
  void rotaryMotion(const Motion& m, long long mi, const std::vector<Q>& path,
                    const std::vector<std::vector<Q>>& extraPaths, const std::vector<Q>& arcExtremes, bool rapid,
                    double extra, PathKind kind) {
    auto fail = [&](const std::string& why) { cannot(m.program, m.line, mi, why, &m); };
    JointValues from, to;
    std::string why;
    if (!resolveRotary(m, from, to, why)) return fail(why);
    bool turning = false;
    for (const auto& [a, v] : from) turning = turning || v != to.at(a);
    if (turning && (path.size() != 2 || !extraPaths.empty() || m.machineCoords || m.g28Block ||
                    (m.kind != MotionKind::kRapid && m.kind != MotionKind::kLinear)))
      return fail("a rotary axis turns on a motion that is not a single G0/G1 move (not modelled)");
    // Travel: X/Y/Z as on every machine, then the rotary joints.
    bool unknownPos = false;
    for (const auto& p : path) unknownPos = unknownPos || !allKnown(p);
    for (const auto& ep : extraPaths)
      for (const auto& p : ep) unknownPos = unknownPos || !allKnown(p);
    for (std::size_t k = 0; k < path.size(); ++k) {
      if (k == 0 && path.size() > 1 && path[0] == lastLimitCheck_) continue;
      limits(path[k], m.program, m.line, mi, &m);
    }
    for (const auto& ep : extraPaths)
      for (std::size_t k = 1; k + 1 < ep.size(); ++k) limits(ep[k], m.program, m.line, mi, &m);
    for (const auto& p : arcExtremes) limits(p, m.program, m.line, mi, &m);
    lastLimitCheck_ = path.back();
    rotaryLimits(from, to, path.back(), m, mi);
    if (unknownPos) {
      if (turning) return fail("a rotary axis turns while the X/Y/Z start position is not known");
      std::vector<JointValues> pts;
      for (const auto& p : path) pts.push_back(joints(p, from));
      for (const auto& ep : extraPaths)
        for (const auto& p : ep) pts.push_back(joints(p, from));
      if (!replay_->verticallySeparated(pts, why)) return fail(why);
      assume("motions from an unknown X/Y position are accepted only when every tool and machine body stays " +
             fmt(opt_.nearMissClearance) + " mm or more above or below everything it could reach");
      feedChecks(m, path, mi);
      recordPath(mi, kind, m.program, m.line, path, {}, true);
      q_ = path.back();
      ++res_.simulatedMotions;
      return;
    }
    if (turning && m.kind == MotionKind::kLinear)
      assume("feed-rate limits are not checked on feed moves that turn a rotary axis (how F is read there is a "
             "later milestone)");
    feedChecks(m, turning ? std::vector<Q>{} : path, mi);

    ReplayMotion rm;
    std::vector<std::vector<JointLeg>> planned;
    if (turning) {
      auto plan = planJointPaths(*kin_, opt_, joints(path[0], from), joints(path[1], to), rapid);
      if (!plan.ok()) return fail(plan.error().message);
      planned = std::move(plan).value();
      for (const auto& p : planned) rm.legs.insert(rm.legs.end(), p.begin(), p.end());
      rm.cutLegs = planned.front();
    } else {
      std::vector<Seg> segs;
      for (std::size_t k = 0; k + 1 < path.size(); ++k) {
        if (rapid) {
          for (auto& sg : rapidSegments(path[k], path[k + 1])) segs.push_back(sg);
        } else {
          segs.push_back({path[k], path[k + 1], extra, {}});
        }
        rm.cutLegs.push_back({joints(path[k], from), joints(path[k + 1], from)});
      }
      for (const auto& ep : extraPaths)
        for (std::size_t k = 0; k + 1 < ep.size(); ++k) segs.push_back({ep[k], ep[k + 1], 0.0, {}});
      if (path.size() == 1) segs.push_back({q_, q_, extra, {}});
      for (const auto& sg : segs) rm.legs.push_back({joints(sg.a, from), joints(sg.b, from)});
      rm.extraClearance = extra;
    }
    const bool positioning = !rapid && positioningMove(m);
    if (positioning) positioningMotions_.insert(mi);
    rm.rapid = rapid;
    rm.positioning = positioning;
    rm.motionIndex = mi;
    rm.workZero = workZero(m);
    auto res = replay_->motion(rm);
    if (!res.ok()) return fail("collision query failed: " + res.error().message);
    addReplayIssues(res.value(), m, mi);
    if (turning) recordRotaryPath(mi, kind, m, planned);
    else recordPath(mi, kind, m.program, m.line, path, {}, false, extraPaths);
    q_ = path.back();
    ++res_.simulatedMotions;
  }

  // One M06 leg on a rotary machine (toolChangeLeg; travel of X/Y/Z already checked).
  void rotaryToolChangeLeg(const Q& from, const Q& to, const std::string& program, int line, long long nextMotion,
                           const std::string& what, const Motion& pseudo) {
    for (const auto& [a, v] : rot_)
      if (!known(v)) {
        cannot(program, line, nextMotion, what + ": the " + a + " position is not known, so the table cannot be placed");
        return;
      }
    if (!allKnown(from)) {
      std::string why;
      if (!replay_->verticallySeparated({joints(from, rot_), joints(to, rot_)}, why)) {
        cannot(program, line, nextMotion, what + " starts from an unknown position: " + why);
        return;
      }
      assume("an M06 move to the tool-change position from an unknown position (" + where(program, line) +
             ") is accepted only when every tool and machine body stays " + fmt(opt_.nearMissClearance) +
             " mm or more above or below everything it could reach");
      recordPath(nextMotion, PathKind::kToolChangeMove, program, line, {from, to}, {}, true);
      return;
    }
    ReplayMotion rm;
    for (const auto& sg : rapidSegments(from, to)) rm.legs.push_back({joints(sg.a, rot_), joints(sg.b, rot_)});
    rm.cutLegs = {{joints(from, rot_), joints(to, rot_)}};
    rm.rapid = true;
    rm.motionIndex = nextMotion;
    rm.workZero = workZero(pseudo);
    auto res = replay_->motion(rm);
    if (!res.ok()) {
      cannot(program, line, nextMotion, "collision query failed: " + res.error().message);
      return;
    }
    for (auto& is : res.value()) is.message = what + ": " + is.message;
    addReplayIssues(res.value(), pseudo, nextMotion);
    ++res_.toolChangeMoves;
    recordPath(nextMotion, PathKind::kToolChangeMove, program, line, {from, to}, {}, false);
  }

  // Result path of one motion (or tool-change move) as swept: the main polyline, and every other
  // polyline swept for it (the dog-leg of each rapid leg, Z-first for G28 without axis words).
  void recordPath(long long mi, PathKind kind, const std::string& program, int line, const std::vector<Q>& path,
                  const std::vector<Seg>& segs, bool fromUnknown, const std::vector<std::vector<Q>>& extra = {}) {
    SweptPath p;
    p.motionIndex = mi;
    p.kind = kind;
    p.program = program;
    p.line = line;
    p.tool = tool_;
    p.fromUnknown = fromUnknown;
    auto v = [](const Q& q) { return Vec3{q[0], q[1], q[2]}; };
    for (const auto& q : path) p.joints.push_back(v(q));
    // Dog-leg: the segments rapidSegments() added after each straight leg, chained.
    if (!fromUnknown && (kind == PathKind::kRapid || kind == PathKind::kHome ||
                         kind == PathKind::kMachineCoordinates || kind == PathKind::kToolChangeMove)) {
      std::vector<Vec3> dog;
      for (std::size_t k = 0; k + 1 < path.size(); ++k) {
        const auto legs = rapidSegments(path[k], path[k + 1]);
        if (legs.size() < 2) {
          dog.push_back(v(path[k]));
          continue;
        }
        for (std::size_t j = 1; j < legs.size(); ++j) dog.push_back(v(legs[j].a));
      }
      if (!path.empty()) dog.push_back(v(path.back()));
      if (dog != p.joints) p.alternates.push_back(dog);
    }
    (void)segs;
    for (const auto& ep : extra) {
      std::vector<Vec3> e;
      for (const auto& q : ep) e.push_back(v(q));
      p.alternates.push_back(e);
    }
    if (rotary_) p.rotary.assign(p.joints.size(), rot_);   // rotary machines: the joints stand still
    if (opt_.sweptPathSink) opt_.sweptPathSink(std::move(p));
    else res_.sweptPaths.push_back(std::move(p));
  }

  // Every moving-vs-static body set of every world stays vertically apart by more than the
  // near-miss clearance at both ends of every segment; unknown axes must be horizontal and
  // linear so they cannot change heights.
  bool verticallySeparated(const std::vector<Q>& path, std::string& why) const {
    for (int a = 0; a < 3; ++a) {
      bool unk = false;
      for (const auto& p : path) unk = unk || !known(p[a]);
      if (!unk) continue;
      const Link& l = kin_->link(static_cast<std::size_t>(kin_->linkOfAddress(kAxisName[a])));
      if (std::fabs(l.joint.axis.z) > 1e-12 || l.joint.type != JointType::kLinear) {
        why = std::string(kAxisName[a]) + " machine position unknown" + (a == 2 && !zWhy_.empty() ? " (" + zWhy_ + ")" : "");
        return false;
      }
    }
    for (const auto& w : worlds_) {
      double movLo = std::numeric_limits<double>::infinity(), movHi = -movLo;
      double staLo = movLo, staHi = -movLo;
      bool anyMov = false, anySta = false;
      for (const auto& p : path) {
        Q q = p;
        for (auto& v : q)
          if (!known(v)) v = 0.0;  // horizontal axes do not change heights
        const auto ps = poses(q);
        const Frame rel = compose(inverse(ps[static_cast<std::size_t>(w.staticLink)]), ps[static_cast<std::size_t>(w.movingLink)]);
        for (const auto& wb : w.bodies) {
          if (wb.role == BodyRole::kStock && stockGone_) continue;
          if (!active(wb)) continue;
          if (wb.moving) {
            const Box3 bx = transformBox(wb.localBox, compose(rel, wb.local));
            movLo = std::min(movLo, bx.min.z);
            movHi = std::max(movHi, bx.max.z);
            anyMov = true;
          } else {
            const Box3 bx = transformBox(wb.localBox, wb.local);
            staLo = std::min(staLo, bx.min.z);
            staHi = std::max(staHi, bx.max.z);
            anySta = true;
          }
        }
      }
      if (!anyMov || !anySta) continue;
      const double gap = std::max(movLo - staHi, staLo - movHi);
      if (!(gap > opt_.nearMissClearance)) {
        why = "the start position is unknown (" + std::string(!known(q_[0]) || !known(q_[1]) ? "X/Y" : "an axis") +
              " not established, e.g. after M06 or at program start) and the moving bodies come within " +
              fmt(std::max(gap, 0.0)) + " mm vertically of " + w.label;
        return false;
      }
    }
    return true;
  }

  Frame relPose(const World& w, const WorldBody& wb, const Q& q) const {
    const auto ps = poses(q);
    return compose(compose(inverse(ps[static_cast<std::size_t>(w.staticLink)]), ps[static_cast<std::size_t>(w.movingLink)]),
                   wb.local);
  }

  IssueKind classify(const World& w, const WorldBody& mov, BodyRole other, bool rapid) const {
    (void)rapid;
    if (other == BodyRole::kFixture || mov.role == BodyRole::kFixture) return IssueKind::kFixtureContact;
    if (other == BodyRole::kStock && w.stockWorld) {
      switch (mov.role) {
        case BodyRole::kFlutes: return IssueKind::kRapidIntoStock;
        case BodyRole::kShank: return IssueKind::kShankContact;
        case BodyRole::kHolder: return IssueKind::kHolderContact;
        default: return IssueKind::kSpindleContact;
      }
    }
    return IssueKind::kMachineContact;
  }

  // Level 1 of the contact check (see "Performance" in machine_sim.h). True only if moving body
  // wb, translated from body pose `from` to body pose `to` (body coordinates to the static
  // link frame, as relPose gives them), stays farther than
  // clr + kLevel1Margin from every static body of its world at every instant, so the exact
  // sweep (level 2) at clearance clr cannot report anything and is skipped. The argument, for
  // review:
  //   (1) Moving body cover. A tool part (revolved profile P about local z) lies inside the
  //       union of its bands: for each profile segment k, the local box
  //       [-r_k, r_k]^2 x [z_lo, z_hi], r_k = max radius of the segment's ends, z range = its
  //       ends' z. A point of the solid at height z and radius rho: the horizontal ray from the
  //       axis through it leaves the solid through a profile segment spanning height z with
  //       radius >= rho (profile radii vary linearly along a segment), so it is in that band.
  //       Any other body is covered by its local box (localBox, the mesh bounds), as in
  //       mayReach. The collision world may enlarge revolved solids (FCL: circumscribed
  //       polygons, at most kFclRevolvedMaxOversize = 0.01 mm) and mesh bodies (its own
  //       rounding); kLevel1Margin = 0.1 mm covers that, as it already did in mayReach.
  //   (2) Sweep cover. The move is split into n equal pieces (n > 1 only for moves along two
  //       or more axes; axis-parallel moves are covered exactly by one box). For a piece, the
  //       box of a band posed at both ends (transformBox, conservative for any rotation)
  //       contains the band at every pose in between: a translation moves every point along
  //       a straight line, and a box contains the straight segment between two of its points.
  //       Piece ends are computed by the same expression on both sides of each joint, so
  //       the pieces leave no gap (rounding is far below the margin).
  //   (3) Static bodies. For each static body with box S (local box posed by its fixed
  //       placement), a piece box B is far if B and S are separated on some axis by more than
  //       T = clr + kLevel1Margin (then their Euclidean distance exceeds T). The stock is
  //       also far if the stock height bound says so: every point of the stock mesh lies over
  //       a cell whose clipped square, widened by the mesh's split offset (<= 1e-6 * sqrt(2)
  //       mm, heightmap_mesh.h), contains it, and lies at or below that cell's top. Widening
  //       B's XY footprint by T + 1e-5 and finding every cell top there below B.min.z - T
  //       (HeightBound::maxOver is never below the true maximum) leaves no stock point within
  //       T of B: points over the widened footprint are more than T below B, points outside
  //       it are more than T away horizontally. The bound is taken from the stock mesh the
  //       world holds (or will hold when uploaded), never from a newer, smaller stock.
  //   (4) If every band of every piece is far from every static body, the swept solid is
  //       farther than T from every static body, so every pair distance along the move
  //       exceeds clr by more than the margin, and a sweep obeying the port contract (no
  //       report unless some pair comes within clr; "never misses" is not needed here)
  //       returns nothing. Skipping it changes no result. Anything not proven far goes to
  //       level 2 unchanged.
  bool provablyFar(const WorldBody& wb, const Frame& from, const Frame& to, double clr,
                   const std::vector<const WorldBody*>& statics, const std::vector<Box3>& staticBoxes) const {
    const double T = clr + kLevel1Margin;
    if (!std::isfinite(T)) return false;
    // Step (2) assumes the body only translates between `from` and `to` (true for linear axes).
    // A move that also turns it (a rotary axis) is left to level 2.
    if (!(from.x == to.x) || !(from.y == to.y) || !(from.z == to.z)) return false;
    std::vector<Box3> bands;
    if (!wb.profile.empty()) {
      for (std::size_t k = 0; k + 1 < wb.profile.size(); ++k) {
        const Vec2 p = wb.profile[k], q = wb.profile[k + 1];
        const double r = std::max(p.x, q.x);
        bands.push_back(Box3{{-r, -r, std::min(p.y, q.y)}, {r, r, std::max(p.y, q.y)}});
      }
      // A one-point profile has no segment: fall back to the whole box.
      if (bands.empty()) bands.push_back(wb.localBox);
    } else {
      bands.push_back(wb.localBox);
    }
    for (const auto& b : bands)
      if (b.empty()) return false;
    const Vec3 delta = to.origin - from.origin;
    int axes = 0;
    for (double d : {delta.x, delta.y, delta.z}) axes += std::fabs(d) > 1e-12;
    if (!std::isfinite(norm(delta))) return false;
    const int n = axes >= 2 ? std::clamp(static_cast<int>(std::ceil(norm(delta) / kLevel1PieceLength)), 1, 64) : 1;
    auto poseAt = [&](int k) {
      Frame f = from;
      if (k == n) f.origin = to.origin;
      else if (k > 0) f.origin = from.origin + delta * (static_cast<double>(k) / n);
      return f;
    };
    auto separated = [T](const Box3& a, const Box3& b) {
      return a.min.x > b.max.x + T || b.min.x > a.max.x + T || a.min.y > b.max.y + T || b.min.y > a.max.y + T ||
             a.min.z > b.max.z + T || b.min.z > a.max.z + T;
    };
    const HeightBound& stockBound = stock_->meshBound();
    Frame fa = poseAt(0);
    for (int k = 0; k < n; ++k) {
      const Frame fb = poseAt(k + 1);
      for (const auto& band : bands) {
        Box3 piece = transformBox(band, fa);   // from / to are body poses (relPose)
        const Box3 end = transformBox(band, fb);
        piece.expand(end.min);
        piece.expand(end.max);
        for (std::size_t si = 0; si < statics.size(); ++si) {
          const Box3& sb = staticBoxes[si];
          if (sb.empty() || separated(piece, sb)) continue;
          if (statics[si]->role != BodyRole::kStock || !stockBound.valid()) return false;
          // Stock local frame (its placement is a translation, see buildWorlds; anything
          // else is transformed conservatively by transformBox).
          const Box3 lb = transformBox(piece, inverse(statics[si]->local));
          const double w = T + 1e-5;
          const double top = stockBound.maxOver(lb.min.x - w, lb.max.x + w, lb.min.y - w, lb.max.y + w);
          if (!(top < lb.min.z - T)) return false;
        }
      }
      fa = fb;
    }
    return true;
  }

  // Sweeps every moving body of every world along the segments; returns findings per world.
  void sweepWorld(std::size_t wi, const std::vector<Seg>& segs, bool rapid, bool onlyNonFlute,
                  std::vector<Finding>& out) {
    World& w = worlds_[wi];
    if (w.stockWorld && stockGone_) return;
    // Static bodies' boxes in the static link frame: a moving body whose swept box stays farther
    // than the clearance (plus 0.1 mm for tessellation) from all of them cannot be reported.
    std::vector<Box3> staticBoxes;
    std::vector<const WorldBody*> staticBodies;
    for (const auto& x : w.bodies)
      if (!x.moving) {
        staticBoxes.push_back(transformBox(x.localBox, x.local));
        staticBodies.push_back(&x);
      }
    auto mayReach = [&](const Box3& b, double clr) {
      const double t = clr + kLevel1Margin;
      for (const auto& sb : staticBoxes)
        if (!sb.empty() && !b.empty() && b.min.x <= sb.max.x + t && b.max.x >= sb.min.x - t &&
            b.min.y <= sb.max.y + t && b.max.y >= sb.min.y - t && b.min.z <= sb.max.z + t && b.max.z >= sb.min.z - t)
          return true;
      return false;
    };
    for (std::size_t bi = 0; bi < w.bodies.size(); ++bi) {
      const WorldBody& wb = w.bodies[bi];
      if (!wb.moving) continue;
      if (!active(wb)) continue;
      // Flutes, or a boring bar's oriented bar and insert (role kFlutes). On a feed they are not
      // checked against the stock (cutting; a feed with the spindle stopped is reported as
      // kSpindleOffFeed). The re-check of confirmStock (onlyNonFlute) skips the revolved flutes
      // (V2 decides those) but sweeps the bar and insert again.
      const bool fluteStock = w.stockWorld && wb.role == BodyRole::kFlutes;
      if (fluteStock && (!rapid || (onlyNonFlute && wb.tool == ToolPart::kFlutes))) continue;
      // No near misses for flutes vs stock, nor for the shank (it rides in its own cut).
      bool contact = false, near = fluteStock || (w.stockWorld && wb.tool == ToolPart::kShank);
      for (const auto& s : segs) {
        if (contact) break;
        const Frame from = relPose(w, wb, s.a), to = relPose(w, wb, s.b);
        const double contactClr = s.extra;
        const double nearClr = std::max(0.0, opt_.nearMissClearance - 1e-6) + s.extra;
        Box3 swept = transformBox(wb.localBox, from);
        const Box3 toBox = transformBox(wb.localBox, to);
        if (!toBox.empty()) {
          swept.expand(toBox.min);
          swept.expand(toBox.max);
        }
        // Level 1, coarse: whole-body boxes (also on the reference path, as before).
        if (!mayReach(swept, near ? contactClr : nearClr)) {
          if (opt_.stats) ++opt_.stats->level1Skipped;
          continue;
        }
        if (!opt_.referencePath && provablyFar(wb, from, to, near ? contactClr : nearClr, staticBodies, staticBoxes)) {
          if (opt_.stats) ++opt_.stats->level1Skipped;
          continue;
        }
        if (!uploadStock(w)) {
          sweepError_ = w.label + ": " + stockWhy_;
          return;
        }
        auto sweepAt = [&](double clr) -> std::optional<std::optional<SweepContact>> {
          if (opt_.stats) ++opt_.stats->level2Sweeps;
          auto r = w.cw->sweep(wb.id, from, to, clr);
          if (!r.ok()) {
            sweepError_ = w.label + ": " + wb.name + ": " + r.error().message;
            return std::nullopt;
          }
          return r.value();
        };
        // Near-miss sweep first (its clearance is the larger): nothing within it means no
        // contact either, which saves the second sweep on most motions.
        std::optional<SweepContact> nearHit;
        if (!near) {
          auto r = sweepAt(nearClr);
          if (!r) return;
          if (!*r) continue;
          nearHit = **r;
        }
        auto r = sweepAt(contactClr);
        if (!r) return;
        const bool isContact = r->has_value();
        if (!isContact && !nearHit) continue;
        const SweepContact& c = isContact ? **r : *nearHit;
        const CollisionBodyId other = c.at.first == wb.id ? c.at.second : c.at.first;
        const WorldBody* ob = nullptr;
        for (const auto& x : w.bodies)
          if (x.id == other) ob = &x;
        Finding f;
        f.world = wi;
        f.body = bi;
        f.other = ob ? ob->name : "?";
        f.otherRole = ob ? ob->role : BodyRole::kMachineBody;
        f.distance = c.at.distance;
        f.pointMoving = c.at.first == wb.id ? c.at.pointOnFirst : c.at.pointOnSecond;
        f.pointOther = c.at.first == wb.id ? c.at.pointOnSecond : c.at.pointOnFirst;
        for (int a = 0; a < 3; ++a) f.at[a] = s.a[a] + (s.b[a] - s.a[a]) * c.t;
        if (isContact) {
          f.kind = classify(w, wb, f.otherRole, rapid);
          contact = true;
        } else {
          f.kind = IssueKind::kNearMiss;
          near = true;
        }
        out.push_back(f);
      }
    }
  }

  void sweepAll(const std::vector<Seg>& segs, bool rapid, const Motion& m, long long mi, const std::string& note) {
    sweepError_.clear();
    bool unknownAngleReported = false;
    for (std::size_t wi = 0; wi < worlds_.size(); ++wi) {
      std::vector<Finding> found;
      sweepWorld(wi, segs, rapid, false, found);
      if (!sweepError_.empty()) {
        cannot(m.program, m.line, mi, "collision query failed: " + sweepError_, &m);
        return;
      }
      std::string decided;
      if (worlds_[wi].stockWorld && !found.empty()) {
        if (stockBroken_) {
          cannot(m.program, m.line, mi, "stock contact found but the stock is not tracked (" + stockWhy_ + ")", &m);
          continue;
        }
        if (stock_->meshStale()) confirmStock(wi, segs, rapid, m, mi, found, decided);
        else decided = stockLabel() + ", current";
        if (!rapid && !stockBroken_ && sweepError_.empty()) ownCut(wi, segs, m, mi, found, decided);
        if (!sweepError_.empty()) return;
      }
      for (const auto& f : found) {
        if (boringMode_ == BoringMode::kUnknownAngle && f.kind != IssueKind::kNearMiss &&
            worlds_[wi].bodies[f.body].role == BodyRole::kFlutes) {
          // The revolved flutes hold the insert at every angle; at a fixed but unknown angle a
          // contact of the circle may or may not be one of the insert (fail closed).
          if (!unknownAngleReported) {
            unknownAngleReported = true;
            cannot(m.program, m.line, mi,
                   "T" + std::to_string(tool_) + " is a boring bar and its spindle is stopped " +
                       (m.spindleOriented ? std::string("at the oriented position, but the job does not give the insert "
                                                        "direction (boring_bars insert_direction_deg \"unset\")")
                                          : std::string("without M19 (the insert direction is not known)")) +
                       "; the circle the insert can reach touches " + f.other,
                   &m);
          }
          continue;
        }
        report(f, m, mi, note, decided);
      }
    }
  }

  // A non-flute contact with the stock on a feed: the stock used so far is the state before
  // this motion, but the flutes cut ahead of the shank and holder during the motion (a plunge
  // into its own hole). Check again piece by piece: piece k is swept against the stock after the
  // motion's own cut up to the start of piece k. Pieces are short enough (half the height of
  // the lowest non-flute tool part above the tip, at most 5 mm) that a body trailing the flutes
  // never reaches material the current piece removes, so this never hides a contact; contacts
  // ahead of or beside the cut stay. Each piece exports a stock mesh (stated in the result).
  void ownCut(std::size_t wi, const std::vector<Seg>& segs, const Motion& m, long long mi, std::vector<Finding>& found,
              std::string& decided) {
    const World& w = worlds_[wi];
    bool need = false;
    for (const auto& f : found)
      need = need || (f.kind != IssueKind::kNearMiss && w.bodies[f.body].role != BodyRole::kFlutes);
    if (!need) return;
    commitStock();
    if (stockBroken_) return;
    double gap = assembly_.stickOut;
    if (hasShank_ && assembly_.cutter.fluteLength > 0) gap = std::min(gap, assembly_.cutter.fluteLength);
    const double pieceLen = std::max(opt_.stockResolution, std::min(5.0, 0.5 * gap));
    std::vector<Seg> pieces;
    for (const auto& sg : segs) {
      const double len = distance(tipInSetup(sg.a), tipInSetup(sg.b));
      const int n = std::max(1, static_cast<int>(std::ceil(len / pieceLen)));
      for (int k = 0; k < n; ++k) {
        Seg p = sg;
        for (int a = 0; a < 3; ++a) {
          p.a[a] = sg.a[a] + (sg.b[a] - sg.a[a]) * (static_cast<double>(k) / n);
          p.b[a] = k + 1 == n ? sg.b[a] : sg.a[a] + (sg.b[a] - sg.a[a]) * (static_cast<double>(k + 1) / n);
        }
        pieces.push_back(p);
      }
    }
    std::map<std::size_t, Finding> first;  // body -> first contact (else first near miss)
    for (std::size_t k = 0; k < pieces.size(); ++k) {
      if (k > 0) {
        // A piece of a chord: its ends are not on the arc, so not endsOnPath.
        stock::HeightMapStock::Deviation dev = pieces[k - 1].stockDev;
        dev.endsOnPath = false;
        if (auto st = stock_->removeNow(assembly_, {{tipInSetup(pieces[k - 1].a), tipInSetup(pieces[k - 1].b)}}, dev);
            !st.ok()) {
          stockBroken("height map: " + st.error().message);
          return;
        }
      }
      if (!refreshStock("own cut", mi - 1)) return;
      if (stockGone_) break;
      std::vector<Finding> again;
      sweepWorld(wi, {pieces[k]}, false, true, again);
      if (!sweepError_.empty()) {
        cannot(m.program, m.line, mi, "collision query failed: " + sweepError_, &m);
        found.clear();
        return;
      }
      for (const auto& f : again) {
        auto it = first.find(f.body);
        if (it == first.end()) first.emplace(f.body, f);
        else if (it->second.kind == IssueKind::kNearMiss && f.kind != IssueKind::kNearMiss) it->second = f;
      }
    }
    std::vector<Finding> kept;
    for (const auto& f : found)
      if (w.bodies[f.body].role == BodyRole::kFlutes) kept.push_back(f);
    for (const auto& [b, f] : first) kept.push_back(f);
    found = kept;
    decided = "stock after motion " + std::to_string(mi - 1) + " plus this motion's own cut, in " +
              std::to_string(pieces.size()) + " pieces of at most " + fmt(pieceLen) + " mm";
  }

  // A stock finding on a mesh older than the stock: check again on the current stock.
  void confirmStock(std::size_t wi, const std::vector<Seg>& segs, bool rapid, const Motion& m, long long mi,
                    std::vector<Finding>& found, std::string& decided) {
    commitStock();
    if (stockBroken_) return;
    const World& w = worlds_[wi];
    std::vector<Finding> kept;
    bool nonFlute = false;
    for (const auto& f : found) {
      if (w.bodies[f.body].tool == ToolPart::kFlutes) {
        // Flutes on a rapid: V2's own test on the current snapshot, every swept segment.
        bool clear = true;
        for (const auto& s : segs) {
          auto c = stock_->isClear(tipInSetup(s.a), tipInSetup(s.b), assembly_);
          if (!c.ok()) {
            stockBroken("isClear: " + c.error().message);
            return;
          }
          clear = clear && c.value();
        }
        if (!clear) kept.push_back(f);
      } else {
        nonFlute = true;
      }
    }
    std::vector<Finding> again;
    if (nonFlute) {
      if (!refreshStock("confirm", mi - 1)) return;
      sweepWorld(wi, segs, rapid, true, again);
      if (!sweepError_.empty()) {
        cannot(m.program, m.line, mi, "collision query failed: " + sweepError_, &m);
        found.clear();
        return;
      }
    }
    for (auto& f : again) kept.push_back(f);
    found = kept;
    decided = nonFlute ? stockLabel() + ", current" : "height map after motion " + std::to_string(mi - 1) + " (V2 isClear)";
  }

  void report(const Finding& f, const Motion& m, long long mi, const std::string& note, const std::string& stockState) {
    const World& w = worlds_[f.world];
    const WorldBody& wb = w.bodies[f.body];
    Issue is;
    is.kind = f.kind;
    is.severity = f.kind == IssueKind::kNearMiss ? Severity::kWarning : Severity::kError;
    is.program = m.program;
    is.line = m.line;
    is.motionIndex = mi;
    is.bodies = {wb.name, f.other};
    is.roles = {wb.role, f.otherRole};
    is.distance = f.distance;
    is.axes = axes(f.at);
    fillContext(is, &m);
    if (f.otherRole == BodyRole::kStock) is.stockSnapshot = stockState;
    // Contact point: from the static link frame to the machine (base) frame at the contact
    // pose, and to the motion's work coordinates (part zero of its work offset plus shifts).
    {
      const auto ps = poses(f.at);
      const Frame& st = ps[static_cast<std::size_t>(w.staticLink)];
      const Frame wpInv = inverse(ps[static_cast<std::size_t>(wp_)]);
      const Vec3 zero = workZero(m);
      is.hasContactPoint = true;
      is.contactMachine = st.toParent(f.pointOther);
      is.contactWork = wpInv.toParent(is.contactMachine) - zero;
      is.movingPointMachine = st.toParent(f.pointMoving);
      is.movingPointWork = wpInv.toParent(is.movingPointMachine) - zero;
    }
    is.message = where(m.program, m.line) + ": " + issueKindName(f.kind) + ": " + wb.name + " / " + f.other +
                 (f.kind == IssueKind::kNearMiss ? " within " + fmt(f.distance) + " mm" : "") + " at X" + fmt(f.at[0]) +
                 " Y" + fmt(f.at[1]) + " Z" + fmt(f.at[2]) + " (" + m.wcs +
                 (is.lengthOffset >= 0 ? ", H" + std::to_string(is.lengthOffset) + "=" + fmt(is.lengthOffsetValue) : ", no H") +
                 ", T" + std::to_string(tool_) + ")" + (note.empty() ? "" : " [" + note + "]");
    addIssue(std::move(is));
  }

  Result<MachineSimResult> finish() {
    if (replay_) res_.stockHash = replay_->stockHash();
    // Stable order: event sequence (execution order), then line, kind, bodies.
    std::vector<std::size_t> idx(res_.issues.size());
    for (std::size_t i = 0; i < idx.size(); ++i) idx[i] = i;
    std::stable_sort(idx.begin(), idx.end(), [this](std::size_t a, std::size_t b) {
      const Issue &x = res_.issues[a], &y = res_.issues[b];
      if (keys_[a] != keys_[b]) return keys_[a] < keys_[b];
      if (x.line != y.line) return x.line < y.line;
      if (x.kind != y.kind) return x.kind < y.kind;
      return x.bodies < y.bodies;
    });
    std::vector<Issue> sorted;
    for (auto i : idx) sorted.push_back(std::move(res_.issues[i]));
    res_.issues = std::move(sorted);
    bool error = false, cannotVerify = res_.simulatedMotions != res_.interpretedMotions;
    for (const auto& is : res_.issues) {
      error = error || is.severity == Severity::kError;
      cannotVerify = cannotVerify || is.severity == Severity::kCannotVerify;
    }
    if (res_.simulatedMotions != res_.interpretedMotions) {
      bool explained = false;
      for (const auto& is : res_.issues) explained = explained || is.severity == Severity::kCannotVerify;
      if (!explained) {
        Issue is;
        is.message = "cannot verify: " + std::to_string(res_.simulatedMotions) + " of " +
                     std::to_string(res_.interpretedMotions) + " motions were simulated";
        res_.issues.push_back(is);
      }
    }
    // Founder decision: a program without a single motion verifies nothing ("O1 / M30", or a
    // file that is all comments): cannot verify, never "verified".
    if (res_.interpretedMotions == 0) {
      Issue is;
      is.message = "cannot verify: no motion in the program, so there is nothing to verify";
      res_.issues.push_back(is);
      cannotVerify = true;
    }
    res_.status = error ? RunStatus::kIssuesFound : cannotVerify ? RunStatus::kCannotVerify : RunStatus::kVerified;
    return std::move(res_);
  }

  const MachineSimInput& in_;
  const setup::Setup& setup_;
  const setup::JobFile& job_;
  const MachineDefinition& machine_;
  const CollisionWorldFactory& factory_;
  SimOptions opt_;
  MachineSimResult res_;
  std::vector<long long> keys_;       // sort key per issue
  long long seq_ = 0;
  std::vector<long long> motionSeq_;  // event sequence number of each motion (-1: not reached)

  std::unique_ptr<KinematicModel> kin_;
  int spindle_ = -1, wp_ = -1;
  Q jointMin_{}, jointMax_{}, maxFeed_{}, rapidRate_{};
  std::set<long long> positioningMotions_;   // motions checked as rapids (positioning feed)
  Vec3 setupOrigin_;
  std::vector<World> worlds_;
  double erosion_ = 0.0;
  std::string sweepError_;

  // Program text, single lines (line_words.h).
  ProgramLines lines_;
  std::size_t appliedChanges_ = 0;    // InterpResult::offsetChanges applied so far
  std::size_t nextEvent_ = 0;         // next InterpResult::events entry

  // Control tables as the run changes them (G10). NaN axis / missing register: not known.
  std::map<std::string, Vec3> wo_;
  std::map<std::string, std::string> woWhy_;
  std::map<int, double> hRegs_;       // H register -> geometry + wear
  std::map<int, setup::OffsetRegister> hParts_;
  std::map<int, std::string> hWhy_;
  Vec3 g52Start_;                     // job g52_at_start (zero when unset: a setup issue then)

  // Machine state.
  Q q_{kNaN, kNaN, kNaN};
  Q lastLimitCheck_{kNaN, kNaN, kNaN};
  bool lengthComp_ = false, hKnown_ = true;
  int hRegister_ = -1;
  double hValue_ = 0.0;
  std::string lengthWhy_, zWhy_;
  std::string lengthProgram_;         // where the current G43/G49 state was set
  int lengthLine_ = 0;
  std::set<std::tuple<int, int, double>> lengthChecked_;  // (tool, H, value) checked
  mutable bool usedH_ = false;        // the current motion placed Z with H
  int tool_ = 0;
  bool toolOk_ = false, hasShank_ = false;
  const setup::BoringBarSpec* bar_ = nullptr;   // the spindle tool's boring bar entry, if it is one
  BoringMode boringMode_ = BoringMode::kRevolved;   // for the motion being simulated
  std::string toolWhy_;
  ToolAssembly assembly_;
  // The work offset in force: before the first motion, the dialect's power-up work offset (as the
  // interpreter's; "" when the dialect has none, and then the interpreter refused the program).
  std::string lastWcs_, curWcs_;
  // From the dialect's code parameters (constructor): the tool change's skip_same_tool and
  // whether the reference return cancels tool length compensation (true only when set true).
  setup::OnOffSetting skipSameTool_ = setup::OnOffSetting::kUnset;
  bool homeCancelsLength_ = false;
  Vec3 lastShift_;
  bool g28ViaDone_ = false;
  // Whether an S word has run since program start (Motion::spindleRpm is 0 both after S0 and
  // before any S): kNone none (followed in plain file order), kSeen at least one, kMaybe the
  // flow went through M97/M98/M99 before any S was seen (an S may have run there).
  enum class SWord { kNone, kSeen, kMaybe };
  SWord sWord_ = SWord::kNone;
  bool referenceSpunReported_ = false;   // kReferenceToolInSpindle reported for this load of the tool
  // The current motion's own block changed G43/G49 and places Z with it: the tool length state
  // before the block (for consistent() on Z).
  bool ownBlockLengthChange_ = false, prevLengthComp_ = false, prevHKnown_ = true;
  double prevHValue_ = 0.0;
  std::string prevLengthWhy_;

  // Stock.
  std::unique_ptr<StockTracker> stock_;
  int sinceCommit_ = 0;
  bool stockBroken_ = false, stockGone_ = false;
  std::string stockWhy_;
  std::shared_ptr<const CollisionGeometry> stockGeometry_;   // latest exported stock mesh

  // Tool changer (machine file tool_changer; see "Tool changer" in machine_sim.h).
  struct TableBody {
    std::string name;
    BodyRole role;
    int link;
    Frame local;
    std::shared_ptr<const CollisionGeometry> geom;
    Box3 localBox;
  };
  bool changerOn_ = false;            // the machine file has a tool changer
  std::string changerWhy_;            // non-empty: the check cannot run (every M06 cannot verify)
  int root_ = -1;                     // link the carousel is fixed to (the tree's root)
  bool changerKnown_ = false;         // all four geometry values are measurements (no placeholder)
  bool undersideKnown_ = false;
  double maxGauge_ = 0.0, maxToolRadius_ = 0.0;   // over every tool of the job (and offset-only H)
  int maxGaugeTool_ = 0;
  int offsetOnlyTools_ = 0;   // H registers of tools not in the job: radius unknown, height bound only
  std::vector<TableBody> tableBodies_;   // fixtures and table-side machine bodies (not the stock)

  // Rotary machines (see "Rotary axes" in machine_sim.h). All empty / false on 3-axis machines.
  bool rotary_ = false;
  JointValues partPoseRot_;           // rotary joints for poses(): the work-offset pose
  JointValues rot_;                   // rotary joints now (rad; NaN: not known)
  JointValues lastRotaryLimit_;       // rotary values already checked for travel
  std::unique_ptr<RotaryReplay> replay_;
};

int lineOf(const std::string& message) {
  const auto p = message.find("line ");
  if (p == std::string::npos) return 0;
  return std::atoi(message.c_str() + p + 5);
}

}  // namespace

Result<MachineSimResult> simulateOnMachine(const MachineSimInput& input, const CollisionWorldFactory& factory,
                                           const SimOptions& options) {
  if (!input.setup || !input.assemblies || !input.interp || !input.interpOptions)
    return makeError(ErrorCode::kInvalidArgument, "simulateOnMachine: missing input");
  if (!factory) return makeError(ErrorCode::kInvalidArgument, "simulateOnMachine: no collision world factory");
  if (!(options.nearMissClearance >= 0) || !(options.maxChordDeviation > 0) || !(options.stockResolution > 0) ||
      !(options.stockContactTolerance > 0) || !(options.stockRefreshVolume > 0) || options.stockCommitMotions < 1)
    return makeError(ErrorCode::kInvalidArgument, "simulateOnMachine: option out of range");
  Simulator sim(input, factory, options);
  return sim.run();
}

Result<MachineSimResult> runProgramOnMachine(const setup::Setup& setup, std::string_view mainText,
                                             const std::string& mainName,
                                             const std::map<int, std::string>& subprogramTexts,
                                             const CollisionWorldFactory& factory, const SimOptions& options) {
  MachineSimResult early;
  auto addSetup = [&early](Severity sev, const std::string& program, int line, const std::string& msg) {
    Issue is;
    is.kind = IssueKind::kCannotVerify;
    is.severity = sev;
    is.program = program;
    is.line = line;
    is.message = msg;
    early.issues.push_back(is);
  };
  // V7 pre-run check.
  const setup::ProgramUsage usage = setup::scanRun(setup, mainText, mainName, subprogramTexts);
  std::vector<Issue> pre;
  for (const auto& p : setup::prerunCheck(setup, usage)) {
    Issue is;
    is.kind = IssueKind::kCannotVerify;
    is.severity = p.severity == setup::Severity::kError ? Severity::kError : Severity::kCannotVerify;
    is.program = p.program;
    is.line = p.line;
    is.message = std::string("setup check: ") + setup::issueKindName(p.kind) + ": " + p.message;
    pre.push_back(is);
  }
  auto inputs = setup::buildSimulationInputs(setup, subprogramTexts);
  if (!inputs.ok()) {
    early.issues = pre;
    addSetup(Severity::kCannotVerify, "", 0, "cannot verify: " + inputs.error().message);
    early.status = RunStatus::kCannotVerify;
    return early;
  }
  InterpOptions iopt = inputs.value().options;
  iopt.mainProgramName = mainName;
  auto interp = interpret(mainText, iopt);
  if (!interp.ok()) {
    early.issues = pre;
    addSetup(Severity::kCannotVerify, mainName, lineOf(interp.error().message),
             "cannot verify: the interpreter stopped: " + interp.error().message);
    early.status = RunStatus::kCannotVerify;
    return early;
  }
  MachineSimInput in;
  in.setup = &setup;
  in.assemblies = &inputs.value().assemblies;
  in.interp = &interp.value();
  in.interpOptions = &iopt;
  in.mainText = mainText;
  auto r = simulateOnMachine(in, factory, options);
  if (!r.ok()) return r.error();
  MachineSimResult out = std::move(r).value();
  if (!pre.empty()) {
    out.issues.insert(out.issues.begin(), pre.begin(), pre.end());
    bool error = false, cv = false;
    for (const auto& is : out.issues) {
      error = error || is.severity == Severity::kError;
      cv = cv || is.severity == Severity::kCannotVerify;
    }
    out.status = error ? RunStatus::kIssuesFound : cv ? RunStatus::kCannotVerify : out.status;
  }
  return out;
}

const char* issueKindName(IssueKind kind) {
  switch (kind) {
    case IssueKind::kCannotVerify: return "cannot_verify";
    case IssueKind::kAxisOverTravel: return "axis_overtravel";
    case IssueKind::kFeedOverLimit: return "feed_over_limit";
    case IssueKind::kSpindleOffFeed: return "spindle_off_feed";
    case IssueKind::kRapidIntoStock: return "rapid_into_stock";
    case IssueKind::kShankContact: return "shank_contact";
    case IssueKind::kHolderContact: return "holder_contact";
    case IssueKind::kSpindleContact: return "spindle_contact";
    case IssueKind::kFixtureContact: return "fixture_contact";
    case IssueKind::kMachineContact: return "machine_contact";
    case IssueKind::kToolChangerContact: return "tool_changer_contact";
    case IssueKind::kReferenceToolInSpindle: return "reference_tool_in_spindle";
    case IssueKind::kNearMiss: return "near_miss";
    case IssueKind::kHeightMapRapidIntoStock: return "heightmap_rapid_into_stock";
    case IssueKind::kHeightMapHolderContact: return "heightmap_holder_contact";
    case IssueKind::kHeightMapShankContact: return "heightmap_shank_contact";
    case IssueKind::kToolLengthMismatch: return "tool_length_mismatch";
    case IssueKind::kDexelRapidIntoStock: return "dexel_rapid_into_stock";
    case IssueKind::kDexelHolderContact: return "dexel_holder_contact";
    case IssueKind::kDexelShankContact: return "dexel_shank_contact";
  }
  return "?";
}

const char* severityName(Severity s) {
  switch (s) {
    case Severity::kError: return "error";
    case Severity::kWarning: return "warning";
    case Severity::kCannotVerify: return "cannot_verify";
  }
  return "?";
}

const char* runStatusName(RunStatus s) {
  switch (s) {
    case RunStatus::kVerified: return "verified";
    case RunStatus::kIssuesFound: return "issues_found";
    case RunStatus::kCannotVerify: return "cannot_verify";
  }
  return "?";
}

const char* pathKindName(PathKind k) {
  switch (k) {
    case PathKind::kFeed: return "feed";
    case PathKind::kArc: return "arc";
    case PathKind::kRapid: return "rapid";
    case PathKind::kHome: return "home";
    case PathKind::kMachineCoordinates: return "machine_coordinates";
    case PathKind::kToolChangeMove: return "tool_change_move";
  }
  return "?";
}

const char* bodyRoleName(BodyRole r) {
  switch (r) {
    case BodyRole::kFlutes: return "flutes";
    case BodyRole::kShank: return "shank";
    case BodyRole::kHolder: return "holder";
    case BodyRole::kSpindleBody: return "spindle_body";
    case BodyRole::kMachineBody: return "machine_body";
    case BodyRole::kFixture: return "fixture";
    case BodyRole::kStock: return "stock";
  }
  return "?";
}

}  // namespace cam::sim::machine
