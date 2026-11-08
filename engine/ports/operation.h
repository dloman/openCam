// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
// Port: machining operations (strategies).
//
// Contract
//   generate() is a pure function of its context: no global state, no I/O, no randomness
//   unless seeded from the context. Output RawPasses (unlinked) in the setup frame.
//   Cancellation: check context.cancelled() regularly; return kCancelled promptly.
//   Errors: invalid parameters -> kInvalidArgument naming the parameter.
#pragma once

#include <atomic>
#include <string>
#include <vector>

#include "engine/ports/geometry_kernel.h"
#include "engine/ports/region2d_ops.h"
#include "engine/ports/stock_model.h"
#include "engine/types/frame.h"
#include "engine/types/params.h"
#include "engine/types/tool.h"
#include "engine/types/toolpath.h"

namespace cam {

struct Diagnostic {
  enum class Level { kInfo, kWarning, kError } level = Level::kInfo;
  std::string message;
};

struct ParameterSpec {
  std::string key;
  std::string description;
  ParamValue defaultValue;
  bool required = false;
};

struct OperationContext {
  const GeometryKernel* kernel = nullptr;
  const Region2DOps* region2d = nullptr;
  const StockModel* stock = nullptr;
  ModelHandle model;
  SnapshotId inputStock;
  Frame setupFrame;
  std::vector<FaceId> selectedFaces;
  Tool tool;
  ParamSet params;
  const std::atomic<bool>* cancelFlag = nullptr;

  bool cancelled() const { return cancelFlag && cancelFlag->load(std::memory_order_relaxed); }
};

struct OperationResult {
  RawPasses passes;
  std::vector<Diagnostic> diagnostics;
};

class Operation {
 public:
  virtual ~Operation() = default;
  virtual std::string type() const = 0;                       // "face", "contour", "pocket", ...
  virtual std::vector<ParameterSpec> parameters() const = 0;
  virtual Result<OperationResult> generate(const OperationContext& context) const = 0;
};

}  // namespace cam
