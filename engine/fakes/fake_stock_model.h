// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
// FakeStockModel: either nothing has been cut (every move touches material) or everything has
// been cleared (nothing touches material). Lets linking and verification code be written
// before the height-map stock (package V2) exists.
#pragma once

#include <map>

#include "engine/ports/stock_model.h"

namespace cam::fakes {

class FakeStockModel final : public StockModel {
 public:
  enum class Mode { kAllUncut, kAllCleared };
  explicit FakeStockModel(Mode mode) : mode_(mode) {}

  double resolution() const override { return 0.0; }
  Result<SnapshotId> createBox(const Box3& box) override;
  Result<RemovalResult> remove(SnapshotId base, const Toolpath& toolpath, const ToolAssembly& tool) override;
  Result<bool> isClear(SnapshotId snapshot, Vec3 a, Vec3 b, const ToolAssembly& tool) const override;
  Result<Region2D> materialAtZ(SnapshotId snapshot, double z) const override;
  Result<double> topAt(SnapshotId snapshot, Vec2 xy) const override;

 private:
  Mode mode_;
  std::map<std::uint64_t, Box3> snapshots_;  // every snapshot remembers its stock box
  std::uint64_t next_ = 1;
};

}  // namespace cam::fakes
