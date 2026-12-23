// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
//
// Package V4, level-1 ("far away") test against the stock: a max-height pyramid over a
// HeightGrid (heightmap_mesh.h), answering "what is the highest material over this XY
// rectangle?" with an upper bound in a few hundred lookups at most.
//
// Contract (safety-critical: machine_sim.cc skips the exact FCL sweep on the strength of it)
//   maxOver(x0, x1, y0, y1) >= the top h(i, j) of every cell whose clipped square
//   [xs[i], xs[i+1]] x [ys[j], ys[j+1]] meets the closed rectangle [x0, x1] x [y0, y1];
//   -infinity if no cell meets it; +infinity (never "far") if the grid is not valid or the
//   rectangle is malformed (NaN, x0 > x1). Never lower than the true maximum: a level holds, per tile
//   of 8^L x 8^L cells, the maximum of its cells (levels 1, 2, 3: tiles of 8, 64, 512 cells),
//   and a query reads every tile of one level that touches the cell range (a superset of the
//   cells asked for), choosing the finest level that needs at most kMaxTiles reads.
//   Empty cells (cut through, h <= bottom + 1e-9) keep their stored h, which is >= their
//   (absent) material: still an upper bound.
//   The cell range comes from binary search on xs / ys, so cells are never dropped by
//   rounding; rectangles touching a boundary include both neighbours (closed intervals).
// Built once per exported stock mesh, O(cells).
#pragma once

#include <vector>

#include "engine/sim/machine/heightmap_mesh.h"

namespace cam::sim::machine {

class HeightBound {
 public:
  HeightBound() = default;
  explicit HeightBound(const HeightGrid& grid);

  bool valid() const { return !levels_.empty(); }
  double maxOver(double x0, double x1, double y0, double y1) const;

  static constexpr int kMaxTiles = 256;

 private:
  struct Level {
    int nx = 0, ny = 0;          // tiles
    int shift = 0;               // log2 of the tile size in cells
    std::vector<double> m;       // max per tile, row-major
  };
  std::vector<double> xs_, ys_;
  std::vector<Level> levels_;    // levels_[0]: single cells
};

}  // namespace cam::sim::machine
