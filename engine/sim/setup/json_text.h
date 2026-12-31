// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
//
// Internal to engine/sim/setup: JSON text helpers shared by the readers and writers.
#pragma once

#include <cstddef>
#include <string>
#include <vector>

#include "engine/tools/json_doc.h"
#include "engine/types/vec.h"

namespace cam::sim::setup::detail {

// Shortest decimal text that parses back to exactly `d` ("0" for both zeros). Finite only.
std::string number(double d);
// Degrees text of an angle stored in radians: the shortest decimal d with degToRad(d) == rad
// exactly, so a file's "-30" writes back as "-30" and not as radToDeg's "-29.999999999999996".
// Finite only.
std::string degrees(double rad);
// JSON string literal with escapes.
std::string quoted(const std::string& s);
// "[x, y, z]"
std::string vec(const Vec3& v);
// Compact JSON text of a parsed node (members in file order). Marks the whole node read.
std::string toText(const tools::json::Node& node);
// Placeholder field "tool_library.tools[i]..." with i replaced by toIndex[i]; any other field,
// an index outside toIndex, or toIndex[i] == std::string::npos: unchanged.
std::string remapToolField(const std::string& field, const std::vector<std::size_t>& toIndex);

}  // namespace cam::sim::setup::detail
