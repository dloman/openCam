// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
//
// Package V2: height-map (Z-buffer) implementation of the StockModel port for 3-axis work.
//
// Model: a regular XY grid with spacing `resolution`; each cell stores the top of material at
// its center. Removal lowers cells to the bottom of the swept tool. Exact for flat end mills;
// ball, bull-nose, and conical tips are sampled along each segment (error well below the
// resolution for typical moves). Arcs in the XY plane are subdivided with a chord error of at
// most resolution/4; arcs in other planes return kUnsupported.
//
// Holder collision uses a conservative cylinder: radius = largest holder profile radius,
// starting stickOut above the tool tip. materialAtZ() is not implemented yet (kUnsupported);
// it arrives with adaptive clearing in M2.
#pragma once

#include <map>
#include <memory>
#include <vector>

#include "engine/ports/stock_model.h"

namespace cam::stock {

class HeightMapStock final : public StockModel {
 public:
  explicit HeightMapStock(double resolution = 0.25);

  double resolution() const override { return resolution_; }
  Result<SnapshotId> createBox(const Box3& box) override;
  Result<RemovalResult> remove(SnapshotId base, const Toolpath& toolpath, const ToolAssembly& tool) override;
  Result<bool> isClear(SnapshotId snapshot, Vec3 a, Vec3 b, const ToolAssembly& tool) const override;
  Result<Region2D> materialAtZ(SnapshotId snapshot, double z) const override;
  Result<double> topAt(SnapshotId snapshot, Vec2 xy) const override;

  // Not part of the StockModel port (callers that hold a HeightMapStock directly):
  // Frees a snapshot; later use of its id is kNotFound. Snapshots share nothing, so the others
  // are unaffected. Long simulations release each snapshot once a newer one replaces it.
  Status release(SnapshotId snapshot);

  struct Grid {
    Vec2 origin;          // min corner of the stock box in XY
    int nx = 0, ny = 0;
    double cell = 0.0;
    double bottom = 0.0, top = 0.0;
    std::vector<double> h;  // nx * ny, row-major (j * nx + i)
    double& at(int i, int j) { return h[static_cast<std::size_t>(j) * nx + i]; }
    double at(int i, int j) const { return h[static_cast<std::size_t>(j) * nx + i]; }
    Vec2 center(int i, int j) const { return origin + Vec2{(i + 0.5) * cell, (j + 0.5) * cell}; }
    // A column cut down to the stock bottom holds no material (through holes, cut-offs).
    bool empty(int i, int j) const { return at(i, j) <= bottom + 1e-9; }
  };
  // Read-only view of a snapshot's grid (the cell layout createBox() documents above), for
  // readers that need every cell (the V4 stock mesh export).
  Result<std::shared_ptr<const Grid>> snapshotGrid(SnapshotId snapshot) const { return find(snapshot); }

 private:
  Result<std::shared_ptr<const Grid>> find(SnapshotId id) const;

  double resolution_;
  std::map<std::uint64_t, std::shared_ptr<const Grid>> snapshots_;
  std::uint64_t next_ = 1;
};

// Exposed for tests only (heightmap_stock_test.cc): the per-cell computations of remove().
namespace detail {
// Lowest height the cutter's surface reaches over the cell centre p while its tip moves from a
// to b (+infinity if it never covers p).
double lowestHeight(Vec3 a, Vec3 b, Vec2 p, const Cutter& cutter);
// remove() skips a cell whose height is at or below this bound: lowestHeight() is then at least
// the bound minus rounding (far below the 1e-9 mm remove() allows), so the cell cannot change.
double lowestHeightBound(Vec3 a, Vec3 b, Vec2 p, const Cutter& cutter);
}  // namespace detail

}  // namespace cam::stock
