// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
//
// Minimal JSON reader for the hsim test assets (tests/hsim/manifest.json and the provisional
// setup files). Test-only: it exists because the engine's JSON reader (engine/tools/json_doc)
// is internal to engine/tools. Parses RFC 8259 text; objects keep members in file order and
// duplicate keys are an error. \u escapes outside ASCII are rejected (the assets are ASCII).
#pragma once

#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "engine/types/result.h"

namespace cam::hsim {

struct Json {
  enum class Kind { kNull, kBool, kNumber, kString, kArray, kObject };
  Kind kind = Kind::kNull;
  bool boolean = false;
  double number = 0.0;
  std::string string;
  std::vector<Json> elements;
  std::vector<std::pair<std::string, Json>> members;

  bool isNumber() const { return kind == Kind::kNumber; }
  bool isString() const { return kind == Kind::kString; }
  bool isArray() const { return kind == Kind::kArray; }
  bool isObject() const { return kind == Kind::kObject; }
  // Object member or nullptr.
  const Json* find(std::string_view key) const;
};

Result<Json> parseJson(std::string_view text);

}  // namespace cam::hsim
