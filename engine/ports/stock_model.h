// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
// Port: in-process stock (material remaining after operations).
//
// Bootstrap backend: native height map (package V2), later tri-dexel / voxel.
// Fake: FakeStockModel (everything cleared, or nothing cleared).
//
// Contract
//   Snapshots are immutable. remove() returns a new snapshot; the input stays valid.
//   Frame:       all positions in the setup (WCS) frame, mm.
//   Accuracy:    resolution() is the backend's sampling step; queries are exact to within it.
//   Threading:   const methods are safe concurrently; remove() may run concurrently on
//                different input snapshots.
//   Determinism: same inputs -> same snapshot contents and query answers.
#pragma once

#include <vector>

#include "engine/types/box.h"
#include "engine/types/ids.h"
#include "engine/types/region2d.h"
#include "engine/types/result.h"
#include "engine/types/tool.h"
#include "engine/types/toolpath.h"

namespace cam {

struct StockIssue {
  enum class Kind { kRapidIntoStock, kHolderCollision, kShankCollision } kind;
  std::size_t moveIndex = 0;      // index into Toolpath::moves
  Vec3 position;
};

struct RemovalResult {
  SnapshotId snapshot;
  std::vector<StockIssue> issues; // rapid-into-stock and holder/shank contacts during removal
};

class StockModel {
 public:
  virtual ~StockModel() = default;

  virtual double resolution() const = 0;

  virtual Result<SnapshotId> createBox(const Box3& box) = 0;
  virtual Result<RemovalResult> remove(SnapshotId base, const Toolpath& toolpath,
                                       const ToolAssembly& tool) = 0;

  // True if moving the tool in a straight line from a to b would not touch material.
  virtual Result<bool> isClear(SnapshotId snapshot, Vec3 a, Vec3 b, const ToolAssembly& tool) const = 0;
  // Region of material remaining at height z (for rest machining and adaptive).
  virtual Result<Region2D> materialAtZ(SnapshotId snapshot, double z) const = 0;
  // Top of material at (x, y), or bottom of the stock box if none.
  virtual Result<double> topAt(SnapshotId snapshot, Vec2 xy) const = 0;
};

}  // namespace cam
