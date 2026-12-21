// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
//
// hsim job setup (version 1) and its strict JSON reader. See app/core_api/web/hsim_api.h for the
// format. Strict on purpose (fail closed): unknown keys, wrong types, missing required fields,
// non-finite or out-of-range numbers are errors, never defaults.
//
// The JSON parser here is deliberately tiny (objects, arrays, numbers, strings, true/false/null,
// depth limit, duplicate keys rejected). engine/tools/json_doc does the same job but is private
// to engine/tools; switch to it if its visibility is widened.
#pragma once

#include <map>
#include <string>
#include <string_view>

#include "engine/types/box.h"
#include "engine/types/result.h"
#include "engine/types/tool.h"
#include "engine/types/vec.h"

namespace cam::hsim {

struct Setup {
  std::string wcs = "G54";
  Vec3 workOffset;
  Box3 stock;
  double resolution = 0.5;
  std::map<int, ToolAssembly> tools;  // by T number
};

Result<Setup> parseSetup(std::string_view json);

}  // namespace cam::hsim
