// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
//
// Package V4: stock as a closed triangle mesh, exported from a V2 height-map snapshot, so the
// CollisionWorld (RFC 0008) can test machine and tool bodies against the current material.
//
// Reading the snapshot (readHeightGrid)
//   The cell layout is the one HeightMapStock::createBox() builds today: origin at the box's min
//   corner, square cells of `resolution()`, nx = max(1, ceil(dx / resolution)), likewise ny.
//   readHeightGrid() probes the layout through topAt() (last cell inside, next cell outside),
//   checks the snapshot's grid view (HeightMapStock::snapshotGrid) has exactly that layout, and
//   fails with kInternal otherwise, so a change in V2 cannot silently shift the exported stock.
//   The heights are copied from the view (the values topAt() returns at the cell centres).
//
// Mesh (heightGridMesh)
//   Each non-empty cell is a column [bottom, h] over its square; the last row and column are
//   clipped to the stock box. Cells at or below bottom + 1e-9 are empty (V2's rule: cut
//   through). Equal-height tops and all bottoms are merged into rectangles; vertical walls run
//   between cells of different height. The result is closed, outward oriented, and every edge
//   is used once in each direction (the FCL adapter's requirement):
//     - every rectangle and wall is split at every grid vertex and height its neighbours use,
//       so there are no T-junctions;
//     - where four walls meet on one vertical edge (two cells touching only diagonally, a
//       common pattern on sampled surfaces), the material wedges are kept apart: the vertices
//       at the ends of such edges are duplicated, one copy per wedge, each moved by
//       `splitOffset` (default 1e-6 mm) horizontally toward its own wedge. This is the only
//       place the mesh departs from the columns, by at most splitOffset * sqrt(2).
//   Enclosed volume equals materialVolume() to rounding (plus the split-offset slivers).
//
// Determinism: output depends only on the snapshot heights and the box.
#pragma once

#include <vector>

#include "engine/stock/heightmap/heightmap_stock.h"
#include "engine/types/box.h"
#include "engine/types/ids.h"
#include "engine/types/mesh.h"
#include "engine/types/result.h"

namespace cam::sim::machine {

struct HeightGrid {
  int nx = 0, ny = 0;
  double bottom = 0.0, top = 0.0;
  std::vector<double> xs, ys;   // nx + 1 and ny + 1 cell boundaries, clipped to the box
  std::vector<double> h;        // nx * ny tops at cell centres, row-major (j * nx + i)
  double at(int i, int j) const { return h[static_cast<std::size_t>(j) * nx + i]; }
  bool empty(int i, int j) const { return at(i, j) <= bottom + 1e-9; }
};

// Reads snapshot `snapshot` of `stock`, created by createBox(box) (and remove() calls).
Result<HeightGrid> readHeightGrid(const stock::HeightMapStock& stock, SnapshotId snapshot, const Box3& box);

// Sum over non-empty cells of (h - bottom) * clipped cell area, mm^3.
double materialVolume(const HeightGrid& grid);

// Closed mesh of the columns (see the header comment). kNotFound if no cell holds material.
Result<Mesh> heightGridMesh(const HeightGrid& grid, double splitOffset = 1e-6);

}  // namespace cam::sim::machine
