// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
//
// Read-only JSON document that remembers which members were read. Internal to engine/tools:
// the tool library loader uses it to reject unknown keys, and the importers use it to report
// every field of a foreign format they did not map.
//
// Objects keep members in file order, so unread() lists fields in a deterministic order.
#pragma once

#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "engine/types/result.h"

namespace cam::tools::json {

class Node {
 public:
  enum class Kind { kNull, kBool, kNumber, kString, kArray, kObject };

  Kind kind() const { return kind_; }
  bool isNull() const { return kind_ == Kind::kNull; }
  bool isBool() const { return kind_ == Kind::kBool; }
  bool isNumber() const { return kind_ == Kind::kNumber; }
  bool isString() const { return kind_ == Kind::kString; }
  bool isArray() const { return kind_ == Kind::kArray; }
  bool isObject() const { return kind_ == Kind::kObject; }

  // Scalar values. Calling these marks the node read. Wrong kinds return the zero value;
  // check the kind first.
  bool boolean() const;
  double number() const;
  const std::string& string() const;

  // Array elements (marks this node read; elements are marked when they are read).
  const std::vector<Node>& elements() const;

  // Object member lookup: marks this node and the member read. nullptr when absent.
  const Node* find(std::string_view key) const;
  // Members in file order (marks this node read, not the members).
  const std::vector<std::pair<std::string, Node>>& members() const;

  // Marks this node and everything below it read (for values copied wholesale).
  void markAllRead() const;

  // Paths of members and elements below this node that were never read, for example
  // "data[2].geometry.CSP". `prefix` is this node's own path.
  void unread(const std::string& prefix, std::vector<std::string>& out) const;

  // Short description of the value for messages: "true", "12.5", "\"flat\"", "[...]", "{...}".
  std::string describe() const;

 private:
  friend class Parser;
  Kind kind_ = Kind::kNull;
  bool bool_ = false;
  double number_ = 0.0;
  std::string string_;
  std::vector<Node> elements_;
  std::vector<std::pair<std::string, Node>> members_;
  mutable bool read_ = false;
};

// Parses a complete JSON text (RFC 8259). Duplicate object keys are a parse error.
Result<Node> parse(std::string_view text);

// Reads a whole file. kNotFound when it cannot be opened.
Result<std::string> readFile(const std::string& path);

}  // namespace cam::tools::json
