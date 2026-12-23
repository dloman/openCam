// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
// Strongly typed identifiers. Never pass raw integers or strings for IDs across ports.
#pragma once

#include <compare>
#include <cstdint>
#include <string>

namespace cam {

// Handle to a model loaded into a GeometryKernel backend. Opaque; 0 is invalid.
struct ModelHandle {
  std::uint64_t value = 0;
  bool valid() const { return value != 0; }
  auto operator<=>(const ModelHandle&) const = default;
};

// Persistent B-rep face identifier, stable across re-imports where the kernel can match faces.
struct FaceId {
  std::uint64_t value = 0;
  bool valid() const { return value != 0; }
  auto operator<=>(const FaceId&) const = default;
};

// Immutable stock snapshot produced by a StockModel. 0 is invalid.
struct SnapshotId {
  std::uint64_t value = 0;
  bool valid() const { return value != 0; }
  auto operator<=>(const SnapshotId&) const = default;
};

// Body in a CollisionWorld. Assigned 1, 2, 3, ... in the order bodies are added. 0 is invalid.
struct CollisionBodyId {
  std::uint64_t value = 0;
  bool valid() const { return value != 0; }
  auto operator<=>(const CollisionBodyId&) const = default;
};

// Project-level identifiers are strings (human-readable, stable in files).
struct OperationId {
  std::string value;
  auto operator<=>(const OperationId&) const = default;
};

struct ToolId {
  std::string value;
  auto operator<=>(const ToolId&) const = default;
};

}  // namespace cam
