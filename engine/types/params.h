// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
// Typed parameter sets for operations. Avoids exposing a JSON library through ports;
// the project file codec converts between this and its on-disk representation.
#pragma once

#include <map>
#include <optional>
#include <string>
#include <variant>

namespace cam {

using ParamValue = std::variant<bool, long long, double, std::string>;

class ParamSet {
 public:
  void set(const std::string& key, ParamValue v) { values_[key] = std::move(v); }
  bool has(const std::string& key) const { return values_.count(key) != 0; }

  std::optional<double> getDouble(const std::string& key) const {
    auto it = values_.find(key);
    if (it == values_.end()) return std::nullopt;
    if (auto d = std::get_if<double>(&it->second)) return *d;
    if (auto i = std::get_if<long long>(&it->second)) return static_cast<double>(*i);
    return std::nullopt;
  }
  std::optional<long long> getInt(const std::string& key) const {
    auto it = values_.find(key);
    if (it == values_.end()) return std::nullopt;
    if (auto i = std::get_if<long long>(&it->second)) return *i;
    return std::nullopt;
  }
  std::optional<bool> getBool(const std::string& key) const {
    auto it = values_.find(key);
    if (it == values_.end()) return std::nullopt;
    if (auto b = std::get_if<bool>(&it->second)) return *b;
    return std::nullopt;
  }
  std::optional<std::string> getString(const std::string& key) const {
    auto it = values_.find(key);
    if (it == values_.end()) return std::nullopt;
    if (auto s = std::get_if<std::string>(&it->second)) return *s;
    return std::nullopt;
  }
  const std::map<std::string, ParamValue>& all() const { return values_; }

 private:
  std::map<std::string, ParamValue> values_;  // ordered: deterministic iteration
};

}  // namespace cam
