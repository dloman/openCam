// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
// Port: tool libraries (local files, vendor imports).
//
// Contract
//   Lookups are by ToolId; list() order is deterministic (sorted by id).
//   Importers convert foreign formats (Fusion JSON, ISO 13399) into our Tool type and report
//   every field they could not map.
#pragma once

#include <string>
#include <vector>

#include "engine/types/ids.h"
#include "engine/types/result.h"
#include "engine/types/tool.h"

namespace cam {

class ToolLibrary {
 public:
  virtual ~ToolLibrary() = default;
  virtual Result<Tool> get(const ToolId& id) const = 0;
  virtual std::vector<Tool> list() const = 0;
};

struct ImportedTools {
  std::vector<Tool> tools;
  std::vector<std::string> unmappedFields;
};

class ToolImporter {
 public:
  virtual ~ToolImporter() = default;
  virtual std::string format() const = 0;                     // e.g. "fusion-json"
  virtual Result<ImportedTools> importFile(const std::string& path) const = 0;
};

}  // namespace cam
