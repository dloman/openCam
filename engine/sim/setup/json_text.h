// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
//
// Internal to engine/sim/setup: JSON text helpers shared by the readers and writers.
#pragma once

#include <string>

#include "engine/tools/json_doc.h"
#include "engine/types/vec.h"

namespace cam::sim::setup::detail {

// Shortest decimal text that parses back to exactly `d` ("0" for both zeros). Finite only.
std::string number(double d);
// JSON string literal with escapes.
std::string quoted(const std::string& s);
// "[x, y, z]"
std::string vec(const Vec3& v);
// Compact JSON text of a parsed node (members in file order). Marks the whole node read.
std::string toText(const tools::json::Node& node);

}  // namespace cam::sim::setup::detail
