// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
#include "engine/stock/dexel/dexel_stock.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <optional>
#include <vector>

#include "engine/stock/dexel/det_math.h"
#include "engine/stock/dexel/tool_body.h"

namespace cam::stock::dexel {
namespace {

constexpr double kMaxUm = 2.0e9;  // |z| below 2000 m keeps segment ends inside int32

// ---- Editing tiles during one cut -------------------------------------------------------------

struct Column {
  std::uint32_t n = 0;
  Segment inl[2];
  std::vector<Segment> more;  // all segments when n > 2
  std::span<const Segment> get() const {
    return n <= 2 ? std::span<const Segment>(inl, n) : std::span<const Segment>(more.data(), more.size());
  }
  void set(std::span<const Segment> s) {
    n = static_cast<std::uint32_t>(s.size());
    if (n <= 2) {
      for (std::uint32_t k = 0; k < n; ++k) inl[k] = s[k];
      more.clear();
    } else {
      more.assign(s.begin(), s.end());
    }
  }
};

struct EditTile {
  std::vector<Column> cols = std::vector<Column>(kTileRays);
};

class Editor {
 public:
  explicit Editor(const DexelGrid& base) : base_(base), edits_(base.tiles.size()) {}

  std::span<const Segment> ray(int i, int j) const {
    const int t = base_.tileIndex(i, j);
    if (edits_[t]) return edits_[t]->cols[DexelGrid::localIndex(i, j)].get();
    return base_.tiles[t]->ray(DexelGrid::localIndex(i, j));
  }

  static bool overlaps(std::span<const Segment> segs, std::int32_t A, std::int32_t B) {
    for (const Segment& s : segs)
      if (s.lo < B && s.hi > A) return true;
    return false;
  }

  // Removes the open interval (A, B) from ray (i, j). Returns true if material was removed.
  bool subtract(int i, int j, std::int32_t A, std::int32_t B) {
    const auto segs = ray(i, j);
    if (!overlaps(segs, A, B)) return false;
    scratch_.clear();
    for (const Segment& s : segs) {
      if (s.hi <= A || s.lo >= B) {
        scratch_.push_back(s);
        continue;
      }
      if (s.lo < A) scratch_.push_back({s.lo, A});
      if (s.hi > B) scratch_.push_back({B, s.hi});
    }
    const int t = base_.tileIndex(i, j);
    if (!edits_[t]) {
      auto e = std::make_unique<EditTile>();
      const DexelTile& src = *base_.tiles[t];
      for (int k = 0; k < kTileRays; ++k) e->cols[k].set(src.ray(k));
      edits_[t] = std::move(e);
    }
    edits_[t]->cols[DexelGrid::localIndex(i, j)].set(scratch_);
    return true;
  }

  std::shared_ptr<const DexelGrid> finish() const {
    auto g = std::make_shared<DexelGrid>(base_);
    for (std::size_t t = 0; t < edits_.size(); ++t) {
      if (!edits_[t]) continue;
      auto tile = std::make_shared<DexelTile>();
      tile->offsets.reserve(kTileRays + 1);
      tile->offsets.push_back(0);
      for (const Column& c : edits_[t]->cols) {
        const auto s = c.get();
        tile->segments.insert(tile->segments.end(), s.begin(), s.end());
        tile->offsets.push_back(static_cast<std::uint32_t>(tile->segments.size()));
      }
      tile->segments.shrink_to_fit();
      g->tiles[t] = std::move(tile);
    }
    return g;
  }

 private:
  const DexelGrid& base_;
  std::vector<std::unique_ptr<EditTile>> edits_;
  std::vector<Segment> scratch_;
};

// ---- Bodies and moves -------------------------------------------------------------------------

struct BodyPair {
  ProfileBody compute, verify;
  bool empty() const { return compute.empty() || verify.empty(); }
};

struct ErodedBodies {
  BodyPair cutter, shank, holder;
};

BodyPair pairOf(const ProfileBody& b, double extraRadial) {
  constexpr double m = DexelStock::kMargin;
  return {erode(b, extraRadial + m, m), erode(b, extraRadial + 0.5 * m, 0.5 * m)};
}

ErodedBodies erodedBodies(const CutterBodies& b, double extraRadial) {
  return {pairOf(b.cutter, extraRadial), pairOf(b.shank, 0.0), pairOf(b.holder, 0.0)};
}

struct MoveSpec {
  Vec3 a, b, axis;
  bool rapid = false;
  std::size_t moveIndex = 0;
  const ErodedBodies* bodies = nullptr;
};

// The part of the body above the stock's top can remove or touch nothing. For speed, the computed
// body is cut off where every point above lies at least 0.01 mm over the top of the stock box
// (cuts never add material). The result is unchanged: membership below that level is the same,
// and the verification body stays whole.
ProfileBody belowTop(const ProfileBody& b, const MoveSpec& mv, double zTop) {
  const double az = mv.axis.z;
  if (!(az > 1e-6) || b.rings.size() < 2) return b;
  double reach = 0.0;
  for (const Ring& r : b.rings) reach = std::max(reach, r.rho);
  const double side = std::sqrt(std::max(0.0, mv.axis.x * mv.axis.x + mv.axis.y * mv.axis.y));
  const double hCut = (zTop + 0.01 - std::min(mv.a.z, mv.b.z) + reach * side) / az;
  return truncate(b, hCut);
}

double stockTop(const DexelGrid& g) { return g.box.max.z + 0.002; }  // above the rounded-up box top

std::int32_t umUp(double z) { return static_cast<std::int32_t>(std::clamp(std::ceil(z * kUnitsPerMm), -kMaxUm, kMaxUm)); }
std::int32_t umDown(double z) { return static_cast<std::int32_t>(std::clamp(std::floor(z * kUnitsPerMm), -kMaxUm, kMaxUm)); }

// Calls f(i, j) for every ray whose centre lies in the XY extent of `bb`.
template <class F>
void forRays(const DexelGrid& g, const Box3& bb, F&& f) {
  if (bb.empty()) return;
  const double fi0 = std::ceil((bb.min.x - g.origin.x) / g.cell - 0.5);
  const double fi1 = std::floor((bb.max.x - g.origin.x) / g.cell - 0.5);
  const double fj0 = std::ceil((bb.min.y - g.origin.y) / g.cell - 0.5);
  const double fj1 = std::floor((bb.max.y - g.origin.y) / g.cell - 0.5);
  const int i0 = static_cast<int>(std::clamp(fi0, 0.0, static_cast<double>(g.nx)));
  const int i1 = static_cast<int>(std::clamp(fi1, -1.0, static_cast<double>(g.nx - 1)));
  const int j0 = static_cast<int>(std::clamp(fj0, 0.0, static_cast<double>(g.ny)));
  const int j1 = static_cast<int>(std::clamp(fj1, -1.0, static_cast<double>(g.ny - 1)));
  for (int j = j0; j <= j1; ++j) {
    const double y = g.origin.y + (j + 0.5) * g.cell;
    for (int i = i0; i <= i1; ++i) {
      if (!f(i, j, g.origin.x + (i + 0.5) * g.cell, y)) return;
    }
  }
}

// True if the swept body would remove material somewhere (by the conservative rule).
bool touches(const Editor& ed, const DexelGrid& g, const BodyPair& body, const MoveSpec& mv) {
  if (body.empty()) return false;
  const SweptBody sb(belowTop(body.compute, mv, stockTop(g)), body.verify, mv.a, mv.b - mv.a, mv.axis);
  if (sb.empty() || sb.bounds().min.z > stockTop(g)) return false;
  const std::int32_t zb0 = umDown(sb.bounds().min.z), zb1 = umUp(sb.bounds().max.z);
  bool hit = false;
  forRays(g, sb.bounds(), [&](int i, int j, double x, double y) {
    const auto segs = ed.ray(i, j);
    if (segs.empty() || !Editor::overlaps(segs, zb0, zb1) || segs.back().hi <= umDown(sb.zLowerBound(x, y))) return true;
    double lo, hi;
    if (!sb.rayInterval(x, y, lo, hi)) return true;
    const std::int32_t A = umUp(lo), B = umDown(hi);
    if (A < B && Editor::overlaps(segs, A, B)) {
      hit = true;
      return false;
    }
    return true;
  });
  return hit;
}

struct IssueState {
  std::size_t lastRapid = static_cast<std::size_t>(-1);
  std::size_t lastShank = static_cast<std::size_t>(-1);
  std::size_t lastHolder = static_cast<std::size_t>(-1);
};

void cutMove(Editor& ed, const DexelGrid& g, const MoveSpec& mv, IssueState& st, std::vector<StockIssue>& issues) {
  // Cut first, then check shank and holder against what is left: the flutes clear their own
  // path ahead of the shank on a plunge, so only material the cutter does not reach counts.
  // (A shank leading the flutes into stock, a move toward the holder through material, is
  // therefore reported only where the flutes do not pass.)
  auto checks = [&] {
    if (st.lastHolder != mv.moveIndex && touches(ed, g, mv.bodies->holder, mv)) {
      issues.push_back({StockIssue::Kind::kHolderCollision, mv.moveIndex, mv.a});
      st.lastHolder = mv.moveIndex;
    }
    if (st.lastShank != mv.moveIndex && touches(ed, g, mv.bodies->shank, mv)) {
      issues.push_back({StockIssue::Kind::kShankCollision, mv.moveIndex, mv.a});
      st.lastShank = mv.moveIndex;
    }
  };
  const BodyPair& cut = mv.bodies->cutter;
  if (cut.empty()) return checks();
  const SweptBody sb(belowTop(cut.compute, mv, stockTop(g)), cut.verify, mv.a, mv.b - mv.a, mv.axis);
  if (sb.empty() || sb.bounds().min.z > stockTop(g)) return checks();
  const std::int32_t zb0 = umDown(sb.bounds().min.z), zb1 = umUp(sb.bounds().max.z);
  bool removed = false;
  forRays(g, sb.bounds(), [&](int i, int j, double x, double y) {
    const auto segs = ed.ray(i, j);
    if (segs.empty() || !Editor::overlaps(segs, zb0, zb1) || segs.back().hi <= umDown(sb.zLowerBound(x, y))) return true;
    double lo, hi;
    if (!sb.rayInterval(x, y, lo, hi)) return true;
    const std::int32_t A = umUp(lo), B = umDown(hi);
    if (A < B && ed.subtract(i, j, A, B)) removed = true;
    return true;
  });
  if (removed && mv.rapid && st.lastRapid != mv.moveIndex) {
    issues.push_back({StockIssue::Kind::kRapidIntoStock, mv.moveIndex, mv.b});
    st.lastRapid = mv.moveIndex;
  }
  checks();
}

// ---- Toolpath expansion (remove) ---------------------------------------------------------------

struct Chord {
  Vec3 a, b;
  std::size_t move;
  bool rapid;
  double erosion;  // extra radial erosion for this chord (0 for straight moves)
};

Vec2 rotQuarter(Vec2 v, bool ccw) { return ccw ? Vec2{-v.y, v.x} : Vec2{v.y, -v.x}; }
double len2(Vec2 v) { return std::sqrt(v.x * v.x + v.y * v.y); }
Vec2 unit(Vec2 v) {
  const double n = len2(v);
  return {v.x / n, v.y / n};
}

// XY arc (helix allowed) as chords; see the header comment for the erosion bound.
Status arcChords(Vec3 pos, const ArcMove& arc, std::size_t mi, double tol, std::vector<Chord>& out) {
  if (arc.plane != Plane::kXY) return makeError(ErrorCode::kUnsupported, "dexel: arcs outside XY");
  const Vec2 c{arc.center.x, arc.center.y};
  const Vec2 s0{pos.x - c.x, pos.y - c.y}, e0{arc.to.x - c.x, arc.to.y - c.y};
  const double rs = len2(s0), re = len2(e0);
  if (!(rs > 0.0) || !(re > 0.0)) return makeError(ErrorCode::kInvalidArgument, "dexel: arc of zero radius");
  const Vec2 u = unit(s0), w = unit(e0);
  const bool ccw = arc.ccw;
  auto travelCross = [ccw](Vec2 a, Vec2 b) { return ccw ? cross(a, b) : -cross(a, b); };
  // Pieces of at most a quarter turn: (start direction, end direction, angle).
  struct Piece {
    Vec2 from, to;
    double angle;
  };
  std::vector<Piece> pieces;
  Vec2 v = u;
  for (int k = 0; k < 4 * std::max(0, arc.turns); ++k) {
    pieces.push_back({v, rotQuarter(v, ccw), detmath::kHalfPi});
    v = rotQuarter(v, ccw);
  }
  const bool full = std::fabs(cross(u, w)) <= 1e-12 && dot(u, w) > 0.0;
  if (full) {
    for (int k = 0; k < 4; ++k) {
      pieces.push_back({v, rotQuarter(v, ccw), detmath::kHalfPi});
      v = rotQuarter(v, ccw);
    }
  } else {
    for (int q = 0; q < 4; ++q) {
      const double sc = travelCross(v, w), dt = dot(v, w);
      if (sc > 0.0 && dt >= 0.0) break;
      pieces.push_back({v, rotQuarter(v, ccw), detmath::kHalfPi});
      v = rotQuarter(v, ccw);
    }
    const double sc = travelCross(v, w), dt = dot(v, w);
    pieces.push_back({v, w, detmath::angleFirstQuadrant(std::max(0.0, dt), std::max(0.0, sc))});
  }
  double total = 0.0;
  for (const Piece& p : pieces) total += p.angle;
  // Bisection depth: chord distance bound r * phi^2 / 8 <= tol with phi <= (pi/2) / 2^depth.
  const double rmax = std::max(rs, re);
  int depth = 0;
  while (depth < 20) {
    const double phi = detmath::kHalfPi / static_cast<double>(1 << depth);
    if (rmax * phi * phi * 0.125 <= tol) break;
    ++depth;
  }
  const double phiMax = detmath::kHalfPi / static_cast<double>(1 << depth);
  const double erosion = rmax * phiMax * phiMax * 0.125 + std::fabs(re - rs) + 1e-9 * rmax;
  const bool rapid = arc.type == MoveType::kRapid;
  Vec3 prev = pos;
  double acc = 0.0;
  for (std::size_t pi = 0; pi < pieces.size(); ++pi) {
    std::vector<Vec2> dirs = {pieces[pi].from, pieces[pi].to};
    for (int d = 0; d < depth; ++d) {
      std::vector<Vec2> next;
      next.reserve(dirs.size() * 2);
      for (std::size_t k = 0; k + 1 < dirs.size(); ++k) {
        next.push_back(dirs[k]);
        next.push_back(unit(dirs[k] + dirs[k + 1]));
      }
      next.push_back(dirs.back());
      dirs = std::move(next);
    }
    const double step = pieces[pi].angle / static_cast<double>(dirs.size() - 1);
    for (std::size_t k = 1; k < dirs.size(); ++k) {
      const double ang = acc + step * static_cast<double>(k);
      const double f = total > 0.0 ? ang / total : 1.0;
      const double r = rs + (re - rs) * f;
      Vec3 q{c.x + dirs[k].x * r, c.y + dirs[k].y * r, pos.z + (arc.to.z - pos.z) * f};
      if (pi + 1 == pieces.size() && k + 1 == dirs.size()) q = arc.to;
      out.push_back({prev, q, mi, rapid, erosion});
      prev = q;
    }
    acc += pieces[pi].angle;
  }
  return Status::Ok();
}

}  // namespace

// ---- DexelStock ---------------------------------------------------------------------------------

DexelStock::DexelStock(double resolution, double cornerTolerance)
    : resolution_(resolution > 0.0 ? resolution : 0.25),
      cornerTolerance_(cornerTolerance > 0.0 ? cornerTolerance : resolution_ / 32.0) {}

Result<std::shared_ptr<const DexelGrid>> DexelStock::find(SnapshotId id) const {
  std::lock_guard<std::mutex> lock(mutex_);
  auto it = snapshots_.find(id.value);
  if (it == snapshots_.end()) return makeError(ErrorCode::kNotFound, "dexel: unknown snapshot");
  return it->second;
}

SnapshotId DexelStock::store(std::shared_ptr<const DexelGrid> grid) {
  std::lock_guard<std::mutex> lock(mutex_);
  const std::uint64_t id = next_++;
  snapshots_[id] = std::move(grid);
  return SnapshotId{id};
}

Status DexelStock::release(SnapshotId snapshot) {
  std::lock_guard<std::mutex> lock(mutex_);
  if (snapshots_.erase(snapshot.value) == 0) return makeError(ErrorCode::kNotFound, "dexel: unknown snapshot");
  return Status::Ok();
}

Result<SnapshotId> DexelStock::createBox(const Box3& box) {
  if (box.empty() || !(box.size().x > 0) || !(box.size().y > 0) || !(box.size().z > 0))
    return makeError(ErrorCode::kInvalidArgument, "dexel: empty stock box");
  if (!(std::fabs(box.min.z) * kUnitsPerMm < kMaxUm && std::fabs(box.max.z) * kUnitsPerMm < kMaxUm))
    return makeError(ErrorCode::kInvalidArgument, "dexel: stock box too tall for micrometre segments");
  const double nxd = std::ceil(box.size().x / resolution_), nyd = std::ceil(box.size().y / resolution_);
  if (!(nxd * nyd <= 4.0e8)) return makeError(ErrorCode::kInvalidArgument, "dexel: grid too large");
  auto g = std::make_shared<DexelGrid>();
  g->box = box;
  g->origin = {box.min.x, box.min.y};
  g->cell = resolution_;
  g->nx = std::max(1, static_cast<int>(nxd));
  g->ny = std::max(1, static_cast<int>(nyd));
  g->tilesX = (g->nx + kTileSize - 1) / kTileSize;
  g->tilesY = (g->ny + kTileSize - 1) / kTileSize;
  g->bottom = box.min.z;
  // Rounded outward: the dexels hold at least the box.
  const Segment full{umDown(box.min.z), umUp(box.max.z)};
  auto makeTile = [&](int raysX, int raysY) {
    auto t = std::make_shared<DexelTile>();
    t->offsets.reserve(kTileRays + 1);
    t->offsets.push_back(0);
    for (int lj = 0; lj < kTileSize; ++lj)
      for (int li = 0; li < kTileSize; ++li) {
        if (li < raysX && lj < raysY) t->segments.push_back(full);
        t->offsets.push_back(static_cast<std::uint32_t>(t->segments.size()));
      }
    return std::shared_ptr<const DexelTile>(std::move(t));
  };
  const auto interior = makeTile(kTileSize, kTileSize);
  g->tiles.resize(static_cast<std::size_t>(g->tilesX) * g->tilesY);
  for (int tj = 0; tj < g->tilesY; ++tj)
    for (int ti = 0; ti < g->tilesX; ++ti) {
      const int rx = std::min(kTileSize, g->nx - ti * kTileSize), ry = std::min(kTileSize, g->ny - tj * kTileSize);
      g->tiles[static_cast<std::size_t>(tj) * g->tilesX + ti] =
          (rx == kTileSize && ry == kTileSize) ? interior : makeTile(rx, ry);
    }
  return store(std::move(g));
}

Result<RemovalResult> DexelStock::remove(SnapshotId base, const Toolpath& tp, const ToolAssembly& tool) {
  auto src = find(base);
  if (!src.ok()) return src.error();
  auto bodies = cutterBodies(tool, cornerTolerance_);
  if (!bodies.ok()) return bodies.error();
  std::vector<Chord> chords;
  Vec3 pos = tp.start;
  for (std::size_t mi = 0; mi < tp.moves.size(); ++mi) {
    if (const auto* l = std::get_if<LinearMove>(&tp.moves[mi])) {
      chords.push_back({pos, l->to, mi, l->type == MoveType::kRapid, 0.0});
      pos = l->to;
      continue;
    }
    const auto& arc = std::get<ArcMove>(tp.moves[mi]);
    if (auto st = arcChords(pos, arc, mi, resolution_ / 32.0, chords); !st.ok()) return st.error();
    pos = arc.to;
  }
  const ErodedBodies straight = erodedBodies(bodies.value(), 0.0);
  std::optional<ErodedBodies> arcBodies;
  double arcErosion = -1.0;
  const DexelGrid& g = *src.value();
  Editor ed(g);
  RemovalResult out;
  IssueState st;
  for (const Chord& c : chords) {
    const ErodedBodies* eb = &straight;
    if (c.erosion > 0.0) {
      if (c.erosion != arcErosion) {
        arcBodies = erodedBodies(bodies.value(), c.erosion);
        arcErosion = c.erosion;
      }
      eb = &*arcBodies;
    }
    cutMove(ed, g, MoveSpec{c.a, c.b, {0.0, 0.0, 1.0}, c.rapid, c.move, eb}, st, out.issues);
  }
  out.snapshot = store(ed.finish());
  return out;
}

namespace {
Result<Vec3> unitAxis(Vec3 axis) {
  const double n = norm(axis);
  if (!(std::fabs(n - 1.0) <= 1e-9)) return makeError(ErrorCode::kInvalidArgument, "dexel: tool axis must be a unit vector");
  return axis / n;
}
}  // namespace

Result<RemovalResult> DexelStock::cutPosed(SnapshotId base, std::span<const PosedMove> moves, const ToolAssembly& tool) {
  auto src = find(base);
  if (!src.ok()) return src.error();
  auto bodies = cutterBodies(tool, cornerTolerance_);
  if (!bodies.ok()) return bodies.error();
  std::vector<Vec3> axes;
  axes.reserve(moves.size());
  for (const PosedMove& m : moves) {
    auto a = unitAxis(m.axis);
    if (!a.ok()) return a.error();
    axes.push_back(a.value());
  }
  const ErodedBodies eb = erodedBodies(bodies.value(), 0.0);
  const DexelGrid& g = *src.value();
  Editor ed(g);
  RemovalResult out;
  IssueState st;
  for (std::size_t k = 0; k < moves.size(); ++k)
    cutMove(ed, g, MoveSpec{moves[k].from, moves[k].to, axes[k], moves[k].rapid, moves[k].moveIndex, &eb}, st, out.issues);
  out.snapshot = store(ed.finish());
  return out;
}

Result<bool> DexelStock::isClearPosed(SnapshotId snapshot, const PosedMove& move, const ToolAssembly& tool) const {
  auto src = find(snapshot);
  if (!src.ok()) return src.error();
  auto bodies = cutterBodies(tool, cornerTolerance_);
  if (!bodies.ok()) return bodies.error();
  auto a = unitAxis(move.axis);
  if (!a.ok()) return a.error();
  const ErodedBodies eb = erodedBodies(bodies.value(), 0.0);
  const DexelGrid& g = *src.value();
  const Editor ed(g);
  const MoveSpec mv{move.from, move.to, a.value(), move.rapid, move.moveIndex, &eb};
  return !(touches(ed, g, eb.cutter, mv) || touches(ed, g, eb.shank, mv) || touches(ed, g, eb.holder, mv));
}

Result<bool> DexelStock::isClear(SnapshotId snapshot, Vec3 a, Vec3 b, const ToolAssembly& tool) const {
  return isClearPosed(snapshot, PosedMove{a, b, {0.0, 0.0, 1.0}, false, 0}, tool);
}

Result<Region2D> DexelStock::materialAtZ(SnapshotId snapshot, double) const {
  auto g = find(snapshot);
  if (!g.ok()) return g.error();
  return makeError(ErrorCode::kUnsupported, "dexel: materialAtZ arrives with adaptive clearing (M2)");
}

namespace {
Result<std::pair<int, int>> rayOf(const DexelGrid& g, Vec2 p) {
  const double fi = std::floor((p.x - g.origin.x) / g.cell), fj = std::floor((p.y - g.origin.y) / g.cell);
  if (!(fi >= 0 && fj >= 0 && fi < g.nx && fj < g.ny)) return makeError(ErrorCode::kInvalidArgument, "dexel: point outside stock");
  return std::pair<int, int>{static_cast<int>(fi), static_cast<int>(fj)};
}
}  // namespace

Result<double> DexelStock::topAt(SnapshotId snapshot, Vec2 p) const {
  auto gr = find(snapshot);
  if (!gr.ok()) return gr.error();
  const DexelGrid& g = *gr.value();
  auto ij = rayOf(g, p);
  if (!ij.ok()) return ij.error();
  const auto segs = g.ray(ij.value().first, ij.value().second);
  return segs.empty() ? g.bottom : toMm(segs.back().hi);
}

Result<std::vector<std::pair<double, double>>> DexelStock::segmentsAt(SnapshotId snapshot, Vec2 p) const {
  auto gr = find(snapshot);
  if (!gr.ok()) return gr.error();
  const DexelGrid& g = *gr.value();
  auto ij = rayOf(g, p);
  if (!ij.ok()) return ij.error();
  std::vector<std::pair<double, double>> out;
  for (const Segment& s : g.ray(ij.value().first, ij.value().second)) out.push_back({toMm(s.lo), toMm(s.hi)});
  return out;
}

}  // namespace cam::stock::dexel
