// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
//
// Package V12: Z-grid dexel implementation of the StockModel port, cut by tools in any
// orientation (RFC 0010 section 3, milestone M1). Material along each vertical ray is a list of
// segments, so undercuts and material left above a tilted cut are representable; the height map
// (V2) is the special case of one segment per ray.
//
// Model: see dexel_grid.h (cells, segments in integer micrometres, 32 x 32 copy-on-write tiles)
// and tool_body.h (tool bodies and the exact swept-ray interval).
//
// Cutting
//   remove() (the port; 3-axis toolpaths, tool axis +Z) and cutPosed() (this package; a tool
//   axis per move, any direction) both cut straight moves with a fixed tool orientation: the tool
//   translates from `from` to `to`. Rotation during a move is the caller's to sample
//   (RFC 0010 section 2: engine/sim/machine passes the sampled poses as consecutive moves).
//   Arcs in remove() are XY arcs (helical allowed), split into chords without trig (quarter
//   turns, then bisection), with the tool eroded radially by the chord's distance bound
//   r * phi^2 / 8 <= resolution / 32 (+ any start/end radius mismatch), so each chord's cut stays inside the arc's.
//   Arcs in other planes are kUnsupported (as in the height map).
//
// Conservative rule (what results may state)
//   - XY: material is known on the rays (cell centres) only, at spacing resolution(), exactly as
//     in the height map; between rays nothing is claimed. Contact checks against the mesh must
//     erode bodies by resolution * sqrt(2) / 2 as V4 does for the height map.
//   - Along a ray: a move removes the interval where the ray meets the swept tool body eroded by
//     kMargin (1e-5 mm; arcs add their chord erosion). Every candidate end is verified to lie
//     inside the body eroded by kMargin / 2, and the interval is rounded inward to whole
//     micrometres (zlo up, zhi down). Every removed point therefore lies inside the true swept
//     tool: the stock never loses material the real tool would not remove.
//   - Fidelity: what a move leaves on a ray is the exact swept tool eroded by at most kMargin
//     (normal distance), plus at most 1 um along the ray, for flat, ball, chamfer, spot and drill
//     bodies; bull-nose corners add at most cornerTolerance() (the inscribed corner polyline's
//     sagitta; default resolution / 32); tap and thread-mill bodies are their thread core (inner,
//     see tool_body.h); XY arc chords cost up to resolution / 16 radially on the arc's outer side.
//   - A touch (rapid into stock, shank or holder contact, isClear) is a move that would remove at
//     least one micrometre interval of material on some ray by the same rule: contacts shallower
//     than about 1 um, or between rays, are not reported (the stated resolution).
//
// Tool: tool_body.h's rules. The cutter body removes; the shank (cutting length to stickOut) and
// holder (largest profile radius over the profile length above stickOut) never remove: material
// they would touch stays and is reported as kShankCollision / kHolderCollision (once per move,
// at the move's start). They are checked against the stock after the move's cutter removal (the
// flutes clear the shank's path on a plunge); a shank leading the flutes into material (a move
// toward the holder through stock) is reported only where the flutes do not pass. The height
// map checks its holder before removal.
// kRapidIntoStock: a rapid move whose cutter removes material (once per move, at its end).
// isClear() checks cutter, shank and holder (the height map checks the cutter only).
// materialAtZ() is kUnsupported, as in the height map.
//
// Determinism: IEEE basic operations and sqrt only (det_math.h for the two set-up angles),
// compiled without floating-point contraction (BUILD.bazel), integer segment ends,
// single-threaded cuts, ordered containers: same calls in the same order give byte-identical
// snapshots and issues on every platform (contentHash() is the gate; the wasm test checks the
// native hash).
// Threading: every method is safe to call concurrently (the snapshot table is locked; snapshots
// are immutable and share tiles by reference counting).
#pragma once

#include <cstdint>
#include <map>
#include <memory>
#include <mutex>
#include <span>

#include "engine/ports/stock_model.h"
#include "engine/stock/dexel/dexel_grid.h"

namespace cam::stock::dexel {

// A straight move of the tool tip with a fixed tool orientation, in the workpiece frame.
struct PosedMove {
  Vec3 from;                   // tool tip at the start, mm
  Vec3 to;                     // tool tip at the end, mm
  Vec3 axis{0.0, 0.0, 1.0};    // unit tool axis, tip toward holder (|axis| within 1e-9 of 1)
  bool rapid = false;          // reported as kRapidIntoStock if it removes material
  std::size_t moveIndex = 0;   // copied into StockIssue::moveIndex
};

class DexelStock final : public StockModel {
 public:
  static constexpr double kMargin = 1e-5;  // mm, see the conservative rule above

  // cornerTolerance <= 0 means resolution / 32.
  explicit DexelStock(double resolution = 0.25, double cornerTolerance = 0.0);

  // StockModel port.
  double resolution() const override { return resolution_; }
  Result<SnapshotId> createBox(const Box3& box) override;
  Result<RemovalResult> remove(SnapshotId base, const Toolpath& toolpath, const ToolAssembly& tool) override;
  Result<bool> isClear(SnapshotId snapshot, Vec3 a, Vec3 b, const ToolAssembly& tool) const override;
  Result<Region2D> materialAtZ(SnapshotId snapshot, double z) const override;
  Result<double> topAt(SnapshotId snapshot, Vec2 xy) const override;

  // Not part of the port (callers that hold a DexelStock directly, e.g. engine/sim/machine).
  double cornerTolerance() const { return cornerTolerance_; }
  // Cuts the moves in order into a new snapshot (one snapshot for the whole batch).
  Result<RemovalResult> cutPosed(SnapshotId base, std::span<const PosedMove> moves, const ToolAssembly& tool);
  // True if the move would touch no material (cutter, shank and holder).
  Result<bool> isClearPosed(SnapshotId snapshot, const PosedMove& move, const ToolAssembly& tool) const;
  // Material along ray (i, j) as [lo, hi] pairs in mm, bottom to top (kInvalidArgument outside).
  Result<std::vector<std::pair<double, double>>> segmentsAt(SnapshotId snapshot, Vec2 xy) const;
  // Read-only view of a snapshot (tiles, mesh export, hash; see dexel_grid.h).
  Result<std::shared_ptr<const DexelGrid>> snapshotGrid(SnapshotId snapshot) const { return find(snapshot); }
  // Frees a snapshot; later use of its id is kNotFound. Tiles shared with other snapshots stay.
  Status release(SnapshotId snapshot);

 private:
  Result<std::shared_ptr<const DexelGrid>> find(SnapshotId id) const;
  SnapshotId store(std::shared_ptr<const DexelGrid> grid);

  double resolution_;
  double cornerTolerance_;
  mutable std::mutex mutex_;
  std::map<std::uint64_t, std::shared_ptr<const DexelGrid>> snapshots_;
  std::uint64_t next_ = 1;
};

}  // namespace cam::stock::dexel
