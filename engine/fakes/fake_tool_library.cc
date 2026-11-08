// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
#include "engine/fakes/fake_tool_library.h"

#include <algorithm>

#include "engine/fixtures/fixtures.h"

namespace cam::fakes {

FakeToolLibrary::FakeToolLibrary()
    : tools_{fixtures::flatEndMill10(), fixtures::spotDrill10(), fixtures::drill6_8(),
             fixtures::tapM8x1_25()} {
  std::sort(tools_.begin(), tools_.end(), [](const Tool& a, const Tool& b) { return a.id < b.id; });
}

Result<Tool> FakeToolLibrary::get(const ToolId& id) const {
  for (const auto& t : tools_)
    if (t.id == id) return t;
  return makeError(ErrorCode::kNotFound, "no tool " + id.value);
}

std::vector<Tool> FakeToolLibrary::list() const { return tools_; }

}  // namespace cam::fakes
