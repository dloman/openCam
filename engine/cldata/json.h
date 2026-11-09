// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
//
// Minimal JSON value, writer, and parser used by the CLData codec. Internal to engine/cldata;
// not a general-purpose JSON library. Numbers are written in shortest round-trip form
// (std::to_chars), so write -> read is lossless and output is deterministic.
#pragma once

#include <map>
#include <memory>
#include <string>
#include <string_view>
#include <variant>
#include <vector>

#include "engine/types/result.h"

namespace cam::cldata::json {

struct Value;
using Array = std::vector<Value>;
using Object = std::map<std::string, Value>;  // ordered keys: deterministic output

struct Value {
  std::variant<std::nullptr_t, bool, double, std::string, std::shared_ptr<Array>, std::shared_ptr<Object>> v;

  Value() : v(nullptr) {}
  Value(bool b) : v(b) {}                                      // NOLINT
  Value(double d) : v(d) {}                                    // NOLINT
  Value(int i) : v(static_cast<double>(i)) {}                  // NOLINT
  Value(const char* s) : v(std::string(s)) {}                  // NOLINT
  Value(std::string s) : v(std::move(s)) {}                    // NOLINT
  Value(Array a) : v(std::make_shared<Array>(std::move(a))) {} // NOLINT
  Value(Object o) : v(std::make_shared<Object>(std::move(o))) {} // NOLINT

  bool isNumber() const { return std::holds_alternative<double>(v); }
  bool isString() const { return std::holds_alternative<std::string>(v); }
  bool isBool() const { return std::holds_alternative<bool>(v); }
  bool isArray() const { return std::holds_alternative<std::shared_ptr<Array>>(v); }
  bool isObject() const { return std::holds_alternative<std::shared_ptr<Object>>(v); }

  double number() const { return std::get<double>(v); }
  bool boolean() const { return std::get<bool>(v); }
  const std::string& string() const { return std::get<std::string>(v); }
  const Array& array() const { return *std::get<std::shared_ptr<Array>>(v); }
  const Object& object() const { return *std::get<std::shared_ptr<Object>>(v); }
};

std::string write(const Value& value);
Result<Value> parse(std::string_view text);

// Shortest decimal string that parses back to exactly `d` (finite values only).
std::string formatNumber(double d);

}  // namespace cam::cldata::json
