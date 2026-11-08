// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
#include "engine/fakes/fake_stock_model.h"

namespace cam::fakes {

Result<SnapshotId> FakeStockModel::createBox(const Box3& box) {
  if (box.empty()) return makeError(ErrorCode::kInvalidArgument, "empty stock box");
  const std::uint64_t id = next_++;
  snapshots_[id] = box;
  return SnapshotId{id};
}

Result<RemovalResult> FakeStockModel::remove(SnapshotId base, const Toolpath&, const ToolAssembly&) {
  auto it = snapshots_.find(base.value);
  if (it == snapshots_.end()) return makeError(ErrorCode::kNotFound, "unknown snapshot");
  const std::uint64_t id = next_++;
  snapshots_[id] = it->second;
  return RemovalResult{SnapshotId{id}, {}};
}

Result<bool> FakeStockModel::isClear(SnapshotId snapshot, Vec3, Vec3, const ToolAssembly&) const {
  if (!snapshots_.count(snapshot.value)) return makeError(ErrorCode::kNotFound, "unknown snapshot");
  return mode_ == Mode::kAllCleared;
}

Result<Region2D> FakeStockModel::materialAtZ(SnapshotId snapshot, double z) const {
  auto it = snapshots_.find(snapshot.value);
  if (it == snapshots_.end()) return makeError(ErrorCode::kNotFound, "unknown snapshot");
  Region2D r;
  const Box3& b = it->second;
  if (mode_ == Mode::kAllUncut && z >= b.min.z && z < b.max.z)
    r.loops.push_back(makeRectangle(xy(b.min), xy(b.max)));
  return r;
}

Result<double> FakeStockModel::topAt(SnapshotId snapshot, Vec2) const {
  auto it = snapshots_.find(snapshot.value);
  if (it == snapshots_.end()) return makeError(ErrorCode::kNotFound, "unknown snapshot");
  return mode_ == Mode::kAllUncut ? it->second.max.z : it->second.min.z;
}

}  // namespace cam::fakes
