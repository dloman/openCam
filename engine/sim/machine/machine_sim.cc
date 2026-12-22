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
#include <set>
#include <utility>

#include "engine/sim/machine/block_trace.h"
#include "engine/sim/machine/heightmap_mesh.h"
#include "engine/sim/machine/kinematics.h"
#include "engine/sim/machine/tool_bodies.h"
#include "engine/stock/heightmap/heightmap_stock.h"
#include "engine/types/units.h"

namespace cam::sim::machine {
namespace {

constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();
constexpr double kSyncTol = 1e-6;     // interpreter position vs machine position, mm
constexpr double kLimitTol = 1e-9;    // axis travel, mm
constexpr int kToolGroup = 1 << 20;   // CollisionWorld group of the tool assembly
const char* const kAxisName[3] = {"X", "Y", "Z"};

using Q = std::array<double, 3>;      // machine X, Y, Z (NaN: unknown)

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
// Stock: V2 height map cut by the simulation, with snapshots compacted by transplanting.

struct StockSeg {
  Vec3 a, b;            // tool tip, setup frame
  bool rapid = false;
  long long motion = 0;
};

struct V2Finding {
  StockIssue::Kind kind;
  long long motion;
};

class StockTracker {
 public:
  StockTracker(const Box3& box, double resolution, int maxSnapshots)
      : box_(box), resolution_(resolution), maxSnapshots_(std::max(4, maxSnapshots)) {}

  Status init() {
    stock_ = std::make_unique<stock::HeightMapStock>(resolution_);
    auto id = stock_->createBox(box_);
    if (!id.ok()) return id.error();
    current_ = id.value();
    snapshots_ = 1;
    return Status::Ok();
  }

  void add(long long motion, int tool, const ToolAssembly& assembly, const std::vector<std::pair<Vec3, Vec3>>& segs,
           bool rapid) {
    for (const auto& [a, b] : segs) {
      if (runs_.empty() || runs_.back().tool != tool || distance(runs_.back().segs.back().b, a) > 1e-9)
        runs_.push_back(Run{tool, assembly, {}});
      runs_.back().segs.push_back({a, b, rapid, motion});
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
      for (const auto& s : r.segs)
        tp.moves.push_back(LinearMove{s.b, 0.0, s.rapid ? MoveType::kRapid : MoveType::kCutting});
      auto res = stock_->remove(current_, tp, r.assembly);
      if (!res.ok()) return res.error();
      for (const auto& is : res.value().issues)
        if (is.moveIndex < r.segs.size()) findings.push_back({is.kind, r.segs[is.moveIndex].motion});
      current_ = res.value().snapshot;
      ++snapshots_;
      if (snapshots_ > maxSnapshots_)
        if (auto st = compact(); !st.ok()) return st;
    }
    runs_.clear();
    committedThrough_ = std::max(committedThrough_, lastAdded_);
    return Status::Ok();
  }

  // Removes the tool's sweep along `segs` from the committed stock now, without findings and
  // without advancing committedThrough() (the motion is committed again later; removal is
  // idempotent). Used for the part of the current motion already cut. Requires !pending().
  Status removeNow(const ToolAssembly& assembly, const std::vector<std::pair<Vec3, Vec3>>& segs) {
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
    auto res = stock_->remove(current_, tp, assembly);
    if (!res.ok()) return res.error();
    current_ = res.value().snapshot;
    ++snapshots_;
    if (snapshots_ > maxSnapshots_) return compact();
    return Status::Ok();
  }

  Result<HeightGrid> grid() const { return readHeightGrid(*stock_, current_, box_); }

  // Mesh of the committed stock; marks it as the exported state.
  Result<Mesh> exportMesh(double& volume) {
    auto g = grid();
    if (!g.ok()) return g.error();
    volume = materialVolume(g.value());
    meshVolume_ = volume;
    meshThrough_ = committedThrough_;
    ++meshIndex_;
    return heightGridMesh(g.value());
  }
  double meshVolume() const { return meshVolume_; }
  void setInitialVolume(double v) { meshVolume_ = v; }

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

  // HeightMapStock never frees snapshots (needed change, V2). Copy the current heights into a
  // fresh instance by plunging a tool narrower than one cell at every cut cell centre, then
  // check the copy cell by cell.
  Status compact() {
    auto src = grid();
    if (!src.ok()) return src.error();
    const HeightGrid& g = src.value();
    auto fresh = std::make_unique<stock::HeightMapStock>(resolution_);
    auto base = fresh->createBox(box_);
    if (!base.ok()) return base.error();
    ToolAssembly pin;
    pin.cutter.shape = CutterShape::kFlat;
    pin.cutter.diameter = 0.5 * resolution_;
    const double above = box_.max.z + 1.0;
    Toolpath tp;
    bool first = true;
    for (int j = 0; j < g.ny; ++j)
      for (int i = 0; i < g.nx; ++i) {
        const double h = g.at(i, j);
        if (h >= box_.max.z - 1e-12) continue;
        const double cx = box_.min.x + (i + 0.5) * resolution_, cy = box_.min.y + (j + 0.5) * resolution_;
        if (first) {
          tp.start = {cx, cy, above};
          first = false;
        } else {
          tp.moves.push_back(LinearMove{{cx, cy, above}, 0.0, MoveType::kRapid});
        }
        tp.moves.push_back(LinearMove{{cx, cy, std::max(h, box_.min.z)}, 1.0, MoveType::kCutting});
        tp.moves.push_back(LinearMove{{cx, cy, above}, 1.0, MoveType::kCutting});
      }
    SnapshotId id = base.value();
    if (!first) {
      auto res = fresh->remove(id, tp, pin);
      if (!res.ok()) return res.error();
      id = res.value().snapshot;
    }
    auto copy = readHeightGrid(*fresh, id, box_);
    if (!copy.ok()) return copy.error();
    for (std::size_t k = 0; k < g.h.size(); ++k)
      if (std::fabs(copy.value().h[k] - std::max(g.h[k], box_.min.z)) > 1e-9 &&
          !(g.h[k] >= box_.max.z - 1e-12 && copy.value().h[k] == box_.max.z))
        return makeError(ErrorCode::kInternal, "stock: height-map compaction did not reproduce the stock");
    stock_ = std::move(fresh);
    current_ = id;
    snapshots_ = 2;
    return Status::Ok();
  }

  Box3 box_;
  double resolution_;
  int maxSnapshots_;
  std::unique_ptr<stock::HeightMapStock> stock_;
  SnapshotId current_;
  int snapshots_ = 0;
  std::vector<Run> runs_;
  long long lastAdded_ = -1, committedThrough_ = -1, meshThrough_ = -1;
  int meshIndex_ = 0;
  double meshVolume_ = 0.0;
};

// ---------------------------------------------------------------------------------------------
// Collision worlds

enum class ToolPart { kNone, kFlutes, kShank, kHolder };

struct WorldBody {
  CollisionBodyId id;
  std::string name;
  BodyRole role = BodyRole::kMachineBody;
  int link = -1;
  Frame local;                  // body coordinates -> link home coordinates
  bool moving = false;
  ToolPart tool = ToolPart::kNone;
  Box3 localBox;                // body coordinates
};

struct World {
  std::unique_ptr<CollisionWorld> cw;
  int movingLink = -1, staticLink = -1;
  bool stockWorld = false;      // static side is the stock alone; tool bodies eroded
  std::vector<WorldBody> bodies;
  std::string label;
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
};

struct Finding {
  IssueKind kind;
  std::size_t world;
  std::size_t body;             // moving body index in the world
  std::string other;
  BodyRole otherRole;
  double distance;
  Q at;
};

// ---------------------------------------------------------------------------------------------

class Simulator {
 public:
  Simulator(const MachineSimInput& in, const CollisionWorldFactory& factory, const SimOptions& opt)
      : in_(in), setup_(*in.setup), job_(in.setup->job), machine_(in.setup->machine.machine), factory_(factory),
        opt_(opt) {}

  Result<MachineSimResult> run() {
    res_.interpretedMotions = in_.interp->motions.size();
    if (!prepare()) return finish();
    auto trace = traceExecution(in_.mainText, in_.interpOptions->mainProgramName, in_.interpOptions->subprograms,
                                in_.interpOptions->blockDelete, in_.interpOptions->maxSubprogramNesting,
                                in_.interpOptions->maxBlocks);
    if (!trace.ok()) {
      setupIssue("cannot re-read the program to follow tool changes and offsets: " + trace.error().message);
      return finish();
    }
    const auto& motions = in_.interp->motions;
    std::size_t mi = 0;
    for (const ExecutedBlock& e : trace.value().executed) {
      const BlockWords& b = trace.value().block(e);
      ++seq_;
      if (b.get('T')) selectedTool_ = static_cast<int>(std::lround(*b.get('T')));
      nextMotion_ = static_cast<long long>(mi);
      modal(b, e.program);
      std::size_t consumed = 0;
      while (mi < motions.size() && motions[mi].program == e.program && motions[mi].line == b.line) {
        const Motion& m = motions[mi];
        if (consumed > 0) {
          const Motion& prev = motions[mi - 1];
          if (!(b.hasG(28) || m.fromCycle || m.cutterComp || prev.cutterComp)) break;
        }
        ++seq_;
        motion(m, b, static_cast<long long>(mi));
        ++mi;
        ++consumed;
      }
      if (b.hasM(6)) {
        ++seq_;
        if (consumed > 0)
          cannot(e.program, b.line, static_cast<long long>(mi) - 1,
                 "M06 in a block that also moves: the order of the tool change and the motion is not modelled");
        toolChange(b, e.program, static_cast<long long>(mi));
      }
    }
    if (mi != motions.size())
      cannot(mi < motions.size() ? motions[mi].program : "", mi < motions.size() ? motions[mi].line : 0,
             static_cast<long long>(mi),
             "the interpreter's motions could not be matched to the executed blocks (" + std::to_string(mi) + " of " +
                 std::to_string(motions.size()) + ")");
    // Final V2 second check on whatever was not committed yet.
    if (stock_) commitStock();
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
    if (!kin_->pureTranslation() || kin_->addresses().size() != 3 || kin_->linkOfAddress("X") < 0 ||
        kin_->linkOfAddress("Y") < 0 || kin_->linkOfAddress("Z") < 0) {
      setupIssue("only machines whose moving joints are exactly linear X, Y and Z are simulated so far (milestone 1)");
      return false;
    }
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
    setupOrigin_ = partZero(setupOffset->value);
    if (!machine_.toolChangePosition) assume("the machine file gives no tool-change position: every M06 is 'cannot verify'");

    // Stock.
    stock_ = std::make_unique<StockTracker>(job_.stock, opt_.stockResolution, opt_.maxStockSnapshots);
    if (auto st = stock_->init(); !st.ok()) {
      setupIssue("stock: " + st.error().message);
      return false;
    }
    {
      auto v = stock_->volume();
      if (!v.ok()) {
        setupIssue("stock: " + v.error().message);
        return false;
      }
      stock_->setInitialVolume(v.value());
      res_.stockSnapshots.push_back({0, -1, "initial", v.value()});
    }
    erosion_ = opt_.stockResolution * std::sqrt(2.0) / 2.0 + opt_.stockContactTolerance;
    if (!buildWorlds()) return false;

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
    if (job_.toolLengthReference.kind == setup::ToolLengthReferenceKind::kTableSetter)
      assume("H values are tool setter readings (H = setter top Z + gauge length, setter top Z " +
             fmt(job_.toolLengthReference.setterTopZ) + " mm) and work offset Z is measured from the setter top: "
             "part zero is at machine Z = work offset Z + setter top Z");
    else
      assume("H values are gauge-line-to-tip lengths: part zero is at machine Z = work offset Z");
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
    return true;
  }

  // Joint values for the kinematic model.
  JointValues jv(const Q& q) const { return {{"X", q[0]}, {"Y", q[1]}, {"Z", q[2]}}; }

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
      if (tool && w.stockWorld) {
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
      wb.localBox = tool ? profileBox(g.profile) : meshBox(g.mesh);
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
    return {{"X", q[0]}, {"Y", q[1]}, {"Z", q[2]}};
  }

  void fillContext(Issue& is, const Motion* m) const {
    is.tool = tool_;
    if (m) {
      is.workOffset = m->wcs;
      if (const setup::WorkOffset* w = setup::findWorkOffset(job_, m->wcs)) is.workOffsetValue = w->value;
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

  // ----- modal state from the block words -----------------------------------------------------

  void modal(const BlockWords& b, const std::string& program) {
    if (b.hasG(90)) incremental_ = false;
    if (b.hasG(91)) incremental_ = true;
    const bool g43 = b.hasG(43), g49 = b.hasG(49);
    const bool hasZ = b.get('Z').has_value();
    if (g43 && g49) {
      lengthUnknown(program, b.line, "G43 and G49 in one block");
      return;
    }
    if (g43) {
      auto h = b.get('H');
      if (!h) {
        lengthUnknown(program, b.line, "G43 without H: what the control uses is not modelled");
        return;
      }
      const int reg = static_cast<int>(std::lround(*h));
      double value = 0.0;
      if (reg != 0) {
        auto it = job_.lengthOffsets.find(reg);
        if (it == job_.lengthOffsets.end()) {
          lengthUnknown(program, b.line, "H" + std::to_string(reg) + " is not set in the job");
          return;
        }
        value = it->second.total();
      }
      lengthComp_ = true;
      hKnown_ = true;
      hRegister_ = reg;
      hValue_ = value;
      // In an M06 block the tool changes after this (see run()); V7's pre-run scan checks that
      // pair with the new tool, so V4 does not compare H with the old one here.
      if (!b.hasM(6)) checkToolLength(program, b.line);
      if (!hasZ && !b.hasG(28)) zMayHaveMoved(program, b.line, "G43 without a Z word");
      return;
    }
    if (g49) {
      const bool was = lengthComp_ && (!hKnown_ || hValue_ != 0.0);
      lengthComp_ = false;
      hKnown_ = true;
      hRegister_ = -1;
      hValue_ = 0.0;
      if (was && !hasZ && !b.hasG(28)) zMayHaveMoved(program, b.line, "G49 without a Z word");
      return;
    }
    if (b.get('H') && lengthComp_) lengthUnknown(program, b.line, "H word without G43 while G43 is active");
  }

  // H - S must equal the real gauge length of the tool in the spindle (the same rule as V7's
  // tool_length_mismatch, checked here too so a direct simulateOnMachine() caller can never get
  // "verified" with a wrong H). With no known tool the motions are refused anyway.
  void checkToolLength(const std::string& program, int line) {
    if (tool_ == 0 || hRegister_ <= 0) return;
    auto it = in_.assemblies->find(tool_);
    if (it == in_.assemblies->end()) return;  // reported by setTool
    const double s0 = job_.toolLengthReference.offset();
    const double implied = hValue_ - s0;
    const double real = it->second.gaugeLength;
    if (std::fabs(implied - real) <= job_.lengthCheckTolerance) return;
    Issue is;
    is.kind = IssueKind::kToolLengthMismatch;
    is.severity = Severity::kError;
    is.program = program;
    is.line = line;
    is.motionIndex = nextMotion_;
    is.axes = axes(q_);
    fillContext(is, nullptr);
    is.workOffset = lastWcs_;
    if (const setup::WorkOffset* w = setup::findWorkOffset(job_, lastWcs_)) is.workOffsetValue = w->value;
    is.value = implied;
    is.limit = real;
    is.message = where(program, line) + ": H" + std::to_string(hRegister_) + " " + fmt(hValue_) +
                 (s0 != 0.0 ? " minus setter top Z " + fmt(s0) : std::string()) + " gives tool length " + fmt(implied) +
                 " mm, but T" + std::to_string(tool_) + " has gauge length " + fmt(real) + " mm (tolerance " +
                 fmt(job_.lengthCheckTolerance) + " mm)";
    addIssue(std::move(is));
  }

  void lengthUnknown(const std::string& program, int line, const std::string& why) {
    lengthComp_ = true;
    hKnown_ = false;
    lengthWhy_ = where(program, line) + ": " + why;
  }

  void zMayHaveMoved(const std::string& program, int line, const std::string& why) {
    if (known(q_[2])) {
      q_[2] = kNaN;
      zWhy_ = where(program, line) + ": " + why + " (the control may move Z there)";
    }
  }

  // ----- tool change ---------------------------------------------------------------------------

  void toolChange(const BlockWords& b, const std::string& program, long long nextMotion) {
    const int newTool = selectedTool_;
    using setup::OnOffSetting;
    const OnOffSetting skipSame = setup_.machine.profile.skipSameToolChange;
    const bool sameTool = tool_ != 0 && tool_ == newTool;  // only when the spindle tool is known
    if (sameTool && skipSame == OnOffSetting::kOn) {
      // Haas Setting 49 ON: the control ignores an M06 for the tool already in the spindle.
      // Nothing moves and the tool stays; state carries on unchanged.
      assume("Setting 49 (skip same tool change) is ON: M06 of the tool already in the spindle does not move (" +
             where(program, b.line) + ")");
      return;
    }
    if (!machine_.toolChangePosition) {
      cannot(program, b.line, nextMotion, "M06 but the machine file has no tool-change position");
      q_ = {kNaN, kNaN, kNaN};
      setTool(0, program, b.line, nextMotion);
      return;
    }
    const Vec3 tc = *machine_.toolChangePosition;
    if (tool_ != 0 && allKnown(q_)) {
      // Z to the tool-change height with the old tool, as a rapid.
      Q to = q_;
      to[2] = tc.z;
      Motion pseudo;
      pseudo.kind = MotionKind::kRapid;
      pseudo.program = program;
      pseudo.line = b.line;
      pseudo.tool = tool_;
      pseudo.wcs = lastWcs_;
      std::vector<Seg> segs = rapidSegments(q_, to);
      limits(to, program, b.line, nextMotion, &pseudo);
      sweepAll(segs, true, pseudo, nextMotion, "M06 move to the tool-change position");
      addStock(nextMotion, {q_, to}, true);
      ++res_.toolChangeMoves;
      q_ = to;
    } else {
      assume("the move to the tool-change position at the first M06 (" + where(program, b.line) +
             ") starts from an unknown position and is not checked");
      q_[2] = tc.z;
    }
    if (sameTool && skipSame == OnOffSetting::kOff)
      assume("Setting 49 (skip same tool change) is OFF: M06 of the tool already in the spindle moves Z to the "
             "tool-change position (" + where(program, b.line) + ")");
    q_[2] = tc.z;
    // Setting 49 not known: the move above was swept in case it happens, but Z may as well have
    // stayed where it was, so it is unknown from here (fail closed).
    if (sameTool && skipSame == OnOffSetting::kUnset)
      zMayHaveMoved(program, b.line, "M06 of the tool already in the spindle with Setting 49 (skip same tool change) "
                                     "not set in the machine file");
    switch (opt_.toolChangeXY) {
      case ToolChangeXY::kUnknown: q_[0] = q_[1] = kNaN; break;
      case ToolChangeXY::kStay: break;
      case ToolChangeXY::kMoveToToolChangePosition: q_[0] = tc.x; q_[1] = tc.y; break;
    }
    // Same reason for X/Y: they may have gone to the tool-change position or stayed.
    if (sameTool && skipSame == OnOffSetting::kUnset && opt_.toolChangeXY == ToolChangeXY::kMoveToToolChangePosition)
      q_[0] = q_[1] = kNaN;
    // Stock: cut what the old tool did, refresh the mesh.
    commitStock();
    refreshStockIfChanged("tool change", nextMotion - 1);
    setTool(newTool, program, b.line, nextMotion);
  }

  void setTool(int number, const std::string& program, int line, long long nextMotion) {
    tool_ = number;
    toolOk_ = false;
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
    for (auto& w : worlds_)
      for (auto& wb : w.bodies) {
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
      }
    toolOk_ = true;
  }

  // ----- stock -------------------------------------------------------------------------------

  Vec3 tipInSetup(const Q& q) const {
    const auto p = poses(q);
    const Vec3 tip = p[static_cast<std::size_t>(spindle_)].toParent(toolLocal(assembly_.gaugeLength).origin);
    return inverse(p[static_cast<std::size_t>(wp_)]).toParent(tip) - setupOrigin_;
  }

  void addStock(long long motion, const std::vector<Q>& path, bool rapid) {
    if (!toolOk_ || path.size() < 2) return;
    std::vector<std::pair<Vec3, Vec3>> segs;
    for (std::size_t k = 0; k + 1 < path.size(); ++k) segs.push_back({tipInSetup(path[k]), tipInSetup(path[k + 1])});
    stock_->add(motion, tool_, assembly_, segs, rapid);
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
      is.message = where(is.program, is.line) + ": V2 height-map check: " + issueKindName(is.kind);
      // Ordered with the motion it belongs to.
      keys_.push_back(motionSeq_.count(x.motion) ? motionSeq_.at(x.motion) : seq_);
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
    CollisionGeometry g;
    g.mesh = std::move(mesh).value();
    for (auto& w : worlds_)
      for (auto& wb : w.bodies)
        if (wb.role == BodyRole::kStock) {
          if (auto st = w.cw->setGeometry(wb.id, g); !st.ok()) {
            stockBroken("stock mesh into the collision world: " + st.error().message);
            return false;
          }
          wb.localBox = bounds(g.mesh);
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
  bool machineOf(int a, double p, Vec3 offset, double& out, std::string& why) const {
    if (!known(p)) {
      why = std::string("the interpreter does not know the ") + kAxisName[a] + " position";
      return false;
    }
    out = p + comp(offset, a);
    if (a == 2 && lengthComp_) {
      if (!hKnown_) {
        why = "tool length offset unknown (" + lengthWhy_ + ")";
        return false;
      }
      out += hValue_;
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
    if (!machineOf(a, comp(m.from, a), offset, mq, why)) return false;
    if (std::fabs(mq - q_[a]) > kSyncTol) {
      why = std::string("the interpreter's ") + kAxisName[a] + " start (" + fmt(comp(m.from, a)) +
            ") is not where the machine is (machine " + kAxisName[a] + fmt(q_[a]) +
            ", program " + fmt(q_[a] - (mq - comp(m.from, a))) + ")";
      return false;
    }
    return true;
  }

  std::vector<Seg> rapidSegments(const Q& a, const Q& b) const {
    std::vector<Seg> segs{{a, b, 0.0}};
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
      segs.push_back({prev, p, 0.0});
      prev = p;
    }
    return segs;
  }

  // Chords of an arc motion in machine coordinates (the motion is already consistent).
  bool arcChords(const Motion& m, Vec3 offset, std::vector<Q>& pts, double& extra, std::string& why) const {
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

  void motion(const Motion& m, const BlockWords& b, long long mi) {
    motionSeq_[mi] = seq_;
    lastWcs_ = m.wcs;
    auto fail = [&](const std::string& why) { cannot(m.program, m.line, mi, why, &m); };
    if (tool_ == 0) {
      // "G91 G28 Z0." before the first M06 (a common program start): the spindle goes straight
      // up to machine Z home with whatever tool is in it. Accepted with a stated assumption;
      // every other motion without a known tool cannot be verified.
      const bool zHome = b.hasG(28) && incremental_ && b.get('Z').has_value() && *b.get('Z') == 0.0 &&
                         !b.get('X').has_value() && !b.get('Y').has_value();
      if (zHome && (m.kind == MotionKind::kHome || m.kind == MotionKind::kRapid)) {
        if (m.kind == MotionKind::kHome) {
          q_[2] = 0.0;
          assume("a Z-only G28 retract before the first M06 moves an unknown tool straight up to machine Z home; "
                 "nothing may hang over the tool at program start");
        }
        ++res_.simulatedMotions;
        return;
      }
      return fail("no tool is known in the spindle (no M06 before this motion)");
    }
    if (m.tool != tool_)
      return fail("the interpreter has T" + std::to_string(m.tool) + " in the spindle, the block trace T" +
                  std::to_string(tool_));
    if (!toolOk_) return fail(toolWhy_);
    const setup::WorkOffset* w = setup::findWorkOffset(job_, m.wcs);
    if (!w) return fail(m.wcs + " is not set in the job");
    const Vec3 off = w->value;
    std::string why;
    const bool g28 = b.hasG(28);
    const bool cmd[3] = {b.get('X').has_value(), b.get('Y').has_value(), b.get('Z').has_value()};

    // Machine path (joint space) and whether it is a rapid.
    std::vector<Q> path{q_};
    bool rapid = m.kind == MotionKind::kRapid || m.kind == MotionKind::kHome;
    double extra = 0.0;
    std::vector<Seg> segs;
    if (g28) {
      if (!cmd[0] && !cmd[1] && !cmd[2])
        return fail("G28 without axis words homes every axis on the control, but the interpreter does not model it");
      if (m.kind == MotionKind::kRapid && g28ViaDone_) return fail("unexpected second G28 intermediate motion");
      // Intermediate point.
      Q via = q_;
      for (int a = 0; a < 3; ++a) {
        if (!cmd[a]) continue;
        const double word = *b.get(kAxisName[a][0]);
        if (incremental_ && word == 0.0) continue;  // G91 X0: through the current position
        if (incremental_ && !consistent(a, m, off, why)) return fail(why);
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
    } else if (m.kind == MotionKind::kHome) {
      return fail("home motion outside a G28 block");
    } else if (m.kind == MotionKind::kArc) {
      int u = 0, v = 1, wax = 2;
      if (m.plane == Plane::kXZ) { u = 2; v = 0; wax = 1; }
      if (m.plane == Plane::kYZ) { u = 1; v = 2; wax = 0; }
      if (!consistent(u, m, off, why) || !consistent(v, m, off, why)) return fail(why);
      if ((cmd[wax] && incremental_) || m.cutterComp)
        if (!consistent(wax, m, off, why)) return fail(why);
      std::vector<Q> pts;
      const bool helixKnown = cmd[wax] || consistent(wax, m, off, why);
      if (!arcChords(m, off, pts, extra, why)) return fail(why);
      if (!helixKnown) {
        // Uncommanded helical axis that the interpreter has elsewhere: it stays on the machine.
        if (!known(q_[wax])) return fail(std::string(kAxisName[wax]) + " machine position unknown on an arc");
        for (auto& p : pts) p[wax] = q_[wax];
      }
      path = pts;
      rapid = false;
    } else {
      const bool all = m.fromCycle || m.cutterComp;
      Q to = q_;
      for (int a = 0; a < 3; ++a) {
        const bool dep = all || (cmd[a] && incremental_);
        if (dep && !consistent(a, m, off, why)) return fail((m.fromCycle ? "canned cycle: " : m.cutterComp ? "cutter compensation: " : "G91: ") + why);
        if (all || cmd[a])
          if (!machineOf(a, comp(m.to, a), off, to[a], why)) return fail(why);
      }
      path.push_back(to);
    }

    // Unknown start or end positions: vertical separation or cannot verify.
    bool unknownPos = false;
    for (const auto& p : path) unknownPos = unknownPos || !allKnown(p);
    // Travel at every path point; the start is skipped when the previous motion's end checked it.
    for (std::size_t k = 0; k < path.size(); ++k) {
      if (k == 0 && path.size() > 1 && path[0] == lastLimitCheck_) continue;
      limits(path[k], m.program, m.line, mi, &m);
    }
    lastLimitCheck_ = path.back();
    if (unknownPos) {
      if (!verticallySeparated(path, why)) return fail(why);
      assume("motions from an unknown X/Y position are accepted only when every tool and machine body stays " +
             fmt(opt_.nearMissClearance) + " mm or more above or below everything it could reach");
      q_ = path.back();
      ++res_.simulatedMotions;
      return;
    }

    if ((m.kind == MotionKind::kLinear || m.kind == MotionKind::kArc)) {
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
      }
    }

    for (std::size_t k = 0; k + 1 < path.size(); ++k) {
      if (rapid) {
        for (auto& s : rapidSegments(path[k], path[k + 1])) segs.push_back(s);
      } else {
        segs.push_back({path[k], path[k + 1], extra});
      }
    }
    if (path.size() == 1) segs.push_back({q_, q_, extra});
    sweepAll(segs, rapid, m, mi, "");
    addStock(mi, path, rapid);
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
          if (wb.tool == ToolPart::kShank && !hasShank_) continue;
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

  // Sweeps every moving body of every world along the segments; returns findings per world.
  void sweepWorld(std::size_t wi, const std::vector<Seg>& segs, bool rapid, bool onlyNonFlute,
                  std::vector<Finding>& out) {
    World& w = worlds_[wi];
    if (w.stockWorld && stockGone_) return;
    // Static bodies' boxes in the static link frame: a moving body whose swept box stays farther
    // than the clearance (plus 0.1 mm for tessellation) from all of them cannot be reported.
    std::vector<Box3> staticBoxes;
    for (const auto& x : w.bodies)
      if (!x.moving) staticBoxes.push_back(transformBox(x.localBox, x.local));
    auto mayReach = [&](const Box3& b, double clr) {
      const double t = clr + 0.1;
      for (const auto& sb : staticBoxes)
        if (!sb.empty() && !b.empty() && b.min.x <= sb.max.x + t && b.max.x >= sb.min.x - t &&
            b.min.y <= sb.max.y + t && b.max.y >= sb.min.y - t && b.min.z <= sb.max.z + t && b.max.z >= sb.min.z - t)
          return true;
      return false;
    };
    for (std::size_t bi = 0; bi < w.bodies.size(); ++bi) {
      const WorldBody& wb = w.bodies[bi];
      if (!wb.moving) continue;
      if (wb.tool == ToolPart::kShank && !hasShank_) continue;
      const bool fluteStock = w.stockWorld && wb.tool == ToolPart::kFlutes;
      if (fluteStock && (!rapid || onlyNonFlute)) continue;  // feeding flutes cut the stock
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
        if (!mayReach(swept, near ? contactClr : nearClr)) continue;
        auto sweepAt = [&](double clr) -> std::optional<std::optional<SweepContact>> {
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
      for (const auto& f : found) report(f, m, mi, note, decided);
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
      need = need || (f.kind != IssueKind::kNearMiss && w.bodies[f.body].tool != ToolPart::kFlutes);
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
        if (auto st = stock_->removeNow(assembly_, {{tipInSetup(pieces[k - 1].a), tipInSetup(pieces[k - 1].b)}});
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
      if (w.bodies[f.body].tool == ToolPart::kFlutes) kept.push_back(f);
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
    is.message = where(m.program, m.line) + ": " + issueKindName(f.kind) + ": " + wb.name + " / " + f.other +
                 (f.kind == IssueKind::kNearMiss ? " within " + fmt(f.distance) + " mm" : "") + " at X" + fmt(f.at[0]) +
                 " Y" + fmt(f.at[1]) + " Z" + fmt(f.at[2]) + " (" + m.wcs +
                 (is.lengthOffset >= 0 ? ", H" + std::to_string(is.lengthOffset) + "=" + fmt(is.lengthOffsetValue) : ", no H") +
                 ", T" + std::to_string(tool_) + ")" + (note.empty() ? "" : " [" + note + "]");
    addIssue(std::move(is));
  }

  Result<MachineSimResult> finish() {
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
  std::map<long long, long long> motionSeq_;

  std::unique_ptr<KinematicModel> kin_;
  int spindle_ = -1, wp_ = -1;
  Q jointMin_{}, jointMax_{}, maxFeed_{}, rapidRate_{};
  Vec3 setupOrigin_;
  std::vector<World> worlds_;
  double erosion_ = 0.0;
  std::string sweepError_;

  // Machine state.
  Q q_{kNaN, kNaN, kNaN};
  Q lastLimitCheck_{kNaN, kNaN, kNaN};
  bool incremental_ = false;
  bool lengthComp_ = false, hKnown_ = true;
  int hRegister_ = -1;
  double hValue_ = 0.0;
  std::string lengthWhy_, zWhy_;
  int selectedTool_ = 0, tool_ = 0;
  bool toolOk_ = false, hasShank_ = false;
  std::string toolWhy_;
  ToolAssembly assembly_;
  std::string lastWcs_ = "G54";
  long long nextMotion_ = -1;         // index of the next interpreted motion (for block issues)
  bool g28ViaDone_ = false;

  // Stock.
  std::unique_ptr<StockTracker> stock_;
  int sinceCommit_ = 0;
  bool stockBroken_ = false, stockGone_ = false;
  std::string stockWhy_;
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
  setup::ProgramUsage usage = setup::scanProgramUsage(mainText, mainName, setup.machine.profile.blockDelete);
  for (const auto& [n, text] : subprogramTexts)
    setup::mergeUsage(usage, setup::scanProgramUsage(text, "O" + std::to_string(n), setup.machine.profile.blockDelete));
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
    case IssueKind::kNearMiss: return "near_miss";
    case IssueKind::kHeightMapRapidIntoStock: return "heightmap_rapid_into_stock";
    case IssueKind::kHeightMapHolderContact: return "heightmap_holder_contact";
    case IssueKind::kHeightMapShankContact: return "heightmap_shank_contact";
    case IssueKind::kToolLengthMismatch: return "tool_length_mismatch";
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
