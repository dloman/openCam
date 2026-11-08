// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
// FakeToolLibrary: the four fixture tools (engine/fixtures), in memory.
#pragma once

#include "engine/ports/tool_library.h"

namespace cam::fakes {

class FakeToolLibrary final : public ToolLibrary {
 public:
  FakeToolLibrary();
  Result<Tool> get(const ToolId& id) const override;
  std::vector<Tool> list() const override;

 private:
  std::vector<Tool> tools_;  // sorted by id
};

}  // namespace cam::fakes
