// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
//
// Start of package V3: verify a *posted* NC program by interpreting it (V1) and running every
// motion through a StockModel (V2). Reports rapid-into-stock and holder collisions with the
// source line, plus motions that cannot be simulated (unknown positions, missing tools).
#pragma once

#include <functional>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include "engine/ports/stock_model.h"
#include "engine/sim/interp/gcode_interpreter.h"

namespace cam::sim {

struct ProgramIssue {
  enum class Kind { kRapidIntoStock, kHolderCollision, kUnknownTool, kUnsimulated } kind;
  int line = 0;
  std::string message;
};

struct ProgramCheck {
  SnapshotId finalStock;
  std::vector<ProgramIssue> issues;
  std::size_t simulatedMotions = 0;
};

// Returns the tool assembly for a T number, or nullopt if unknown.
using ToolLookup = std::function<std::optional<ToolAssembly>(int toolNumber)>;

Result<ProgramCheck> checkPostedProgram(std::string_view program, StockModel& stock, SnapshotId initialStock,
                                        const ToolLookup& tools, const InterpOptions& options = {});

}  // namespace cam::sim
