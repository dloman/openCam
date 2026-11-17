// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
#include "engine/tools/json_doc.h"

#include <charconv>
#include <cmath>
#include <cstdint>
#include <fstream>
#include <sstream>

namespace cam::tools::json {

bool Node::boolean() const {
  read_ = true;
  return bool_;
}

double Node::number() const {
  read_ = true;
  return number_;
}

const std::string& Node::string() const {
  read_ = true;
  return string_;
}

const std::vector<Node>& Node::elements() const {
  read_ = true;
  return elements_;
}

const Node* Node::find(std::string_view key) const {
  read_ = true;
  for (const auto& [k, v] : members_) {
    if (k == key) {
      v.read_ = true;
      return &v;
    }
  }
  return nullptr;
}

const std::vector<std::pair<std::string, Node>>& Node::members() const {
  read_ = true;
  return members_;
}

void Node::markAllRead() const {
  read_ = true;
  for (const auto& e : elements_) e.markAllRead();
  for (const auto& m : members_) m.second.markAllRead();
}

void Node::unread(const std::string& prefix, std::vector<std::string>& out) const {
  if (kind_ == Kind::kObject) {
    for (const auto& [k, v] : members_) {
      const std::string path = prefix.empty() ? k : prefix + "." + k;
      if (!v.read_) {
        out.push_back(path);
      } else {
        v.unread(path, out);
      }
    }
  } else if (kind_ == Kind::kArray) {
    for (std::size_t i = 0; i < elements_.size(); ++i) {
      const std::string path = prefix + "[" + std::to_string(i) + "]";
      if (!elements_[i].read_) {
        out.push_back(path);
      } else {
        elements_[i].unread(path, out);
      }
    }
  }
}

std::string Node::describe() const {
  switch (kind_) {
    case Kind::kNull: return "null";
    case Kind::kBool: return bool_ ? "true" : "false";
    case Kind::kNumber: {
      char buf[32];
      auto [p, ec] = std::to_chars(buf, buf + sizeof buf, number_);
      return ec == std::errc() ? std::string(buf, p) : std::string("?");
    }
    case Kind::kString: return "\"" + string_ + "\"";
    case Kind::kArray: return "[...]";
    case Kind::kObject: return "{...}";
  }
  return "?";
}

class Parser {
 public:
  explicit Parser(std::string_view s) : s_(s) {}

  Result<Node> document() {
    Node n;
    if (!value(n, 0)) return fail();
    ws();
    if (i_ != s_.size()) {
      error_ = "trailing characters";
      return fail();
    }
    return n;
  }

 private:
  static constexpr int kMaxDepth = 64;

  Error fail() const {
    // Report a 1-based line for the error position.
    int line = 1;
    for (std::size_t k = 0; k < i_ && k < s_.size(); ++k)
      if (s_[k] == '\n') ++line;
    return makeError(ErrorCode::kParse, "JSON line " + std::to_string(line) + ": " + error_);
  }

  void ws() {
    while (i_ < s_.size() && (s_[i_] == ' ' || s_[i_] == '\t' || s_[i_] == '\n' || s_[i_] == '\r'))
      ++i_;
  }

  bool literal(std::string_view word) {
    if (s_.substr(i_, word.size()) != word) {
      error_ = "invalid literal";
      return false;
    }
    i_ += word.size();
    return true;
  }

  bool value(Node& n, int depth) {
    if (depth > kMaxDepth) {
      error_ = "nesting too deep";
      return false;
    }
    ws();
    if (i_ >= s_.size()) {
      error_ = "unexpected end of input";
      return false;
    }
    const char c = s_[i_];
    if (c == '{') return object(n, depth);
    if (c == '[') return array(n, depth);
    if (c == '"') {
      n.kind_ = Node::Kind::kString;
      return string(n.string_);
    }
    if (c == 't' || c == 'f') {
      n.kind_ = Node::Kind::kBool;
      n.bool_ = c == 't';
      return literal(c == 't' ? "true" : "false");
    }
    if (c == 'n') {
      n.kind_ = Node::Kind::kNull;
      return literal("null");
    }
    return number(n);
  }

  bool number(Node& n) {
    // Validate the RFC 8259 grammar first: from_chars accepts forms JSON does not ("inf", "1.").
    const std::size_t start = i_;
    if (i_ < s_.size() && s_[i_] == '-') ++i_;
    auto digits = [&] {
      const std::size_t d = i_;
      while (i_ < s_.size() && s_[i_] >= '0' && s_[i_] <= '9') ++i_;
      return i_ - d;
    };
    if (i_ < s_.size() && s_[i_] == '0') {
      ++i_;
    } else if (digits() == 0) {
      error_ = "invalid value";
      return false;
    }
    if (i_ < s_.size() && s_[i_] == '.') {
      ++i_;
      if (digits() == 0) {
        error_ = "invalid number";
        return false;
      }
    }
    if (i_ < s_.size() && (s_[i_] == 'e' || s_[i_] == 'E')) {
      ++i_;
      if (i_ < s_.size() && (s_[i_] == '+' || s_[i_] == '-')) ++i_;
      if (digits() == 0) {
        error_ = "invalid number";
        return false;
      }
    }
    double d = 0.0;
    auto [p, ec] = std::from_chars(s_.data() + start, s_.data() + i_, d);
    if (ec != std::errc() || p != s_.data() + i_ || !std::isfinite(d)) {
      error_ = "number out of range";
      return false;
    }
    n.kind_ = Node::Kind::kNumber;
    n.number_ = d;
    return true;
  }

  static void appendUtf8(std::string& out, std::uint32_t cp) {
    if (cp < 0x80) {
      out += static_cast<char>(cp);
    } else if (cp < 0x800) {
      out += static_cast<char>(0xC0 | (cp >> 6));
      out += static_cast<char>(0x80 | (cp & 0x3F));
    } else if (cp < 0x10000) {
      out += static_cast<char>(0xE0 | (cp >> 12));
      out += static_cast<char>(0x80 | ((cp >> 6) & 0x3F));
      out += static_cast<char>(0x80 | (cp & 0x3F));
    } else {
      out += static_cast<char>(0xF0 | (cp >> 18));
      out += static_cast<char>(0x80 | ((cp >> 12) & 0x3F));
      out += static_cast<char>(0x80 | ((cp >> 6) & 0x3F));
      out += static_cast<char>(0x80 | (cp & 0x3F));
    }
  }

  bool hex4(std::uint32_t& out) {
    if (i_ + 4 > s_.size()) {
      error_ = "truncated \\u escape";
      return false;
    }
    unsigned v = 0;
    auto [p, ec] = std::from_chars(s_.data() + i_, s_.data() + i_ + 4, v, 16);
    if (ec != std::errc() || p != s_.data() + i_ + 4) {
      error_ = "invalid \\u escape";
      return false;
    }
    i_ += 4;
    out = v;
    return true;
  }

  bool string(std::string& out) {
    ++i_;  // opening quote
    while (true) {
      if (i_ >= s_.size()) {
        error_ = "unterminated string";
        return false;
      }
      const char c = s_[i_++];
      if (c == '"') return true;
      if (static_cast<unsigned char>(c) < 0x20) {
        error_ = "control character in string";
        return false;
      }
      if (c != '\\') {
        out += c;
        continue;
      }
      if (i_ >= s_.size()) {
        error_ = "unterminated string";
        return false;
      }
      const char e = s_[i_++];
      switch (e) {
        case '"': out += '"'; break;
        case '\\': out += '\\'; break;
        case '/': out += '/'; break;
        case 'b': out += '\b'; break;
        case 'f': out += '\f'; break;
        case 'n': out += '\n'; break;
        case 'r': out += '\r'; break;
        case 't': out += '\t'; break;
        case 'u': {
          std::uint32_t cp = 0;
          if (!hex4(cp)) return false;
          if (cp >= 0xD800 && cp <= 0xDBFF) {
            std::uint32_t lo = 0;
            if (s_.substr(i_, 2) != "\\u") {
              error_ = "unpaired surrogate";
              return false;
            }
            i_ += 2;
            if (!hex4(lo)) return false;
            if (lo < 0xDC00 || lo > 0xDFFF) {
              error_ = "unpaired surrogate";
              return false;
            }
            cp = 0x10000 + ((cp - 0xD800) << 10) + (lo - 0xDC00);
          } else if (cp >= 0xDC00 && cp <= 0xDFFF) {
            error_ = "unpaired surrogate";
            return false;
          }
          appendUtf8(out, cp);
          break;
        }
        default:
          error_ = "invalid escape";
          return false;
      }
    }
  }

  bool array(Node& n, int depth) {
    n.kind_ = Node::Kind::kArray;
    ++i_;
    ws();
    if (i_ < s_.size() && s_[i_] == ']') {
      ++i_;
      return true;
    }
    while (true) {
      Node e;
      if (!value(e, depth + 1)) return false;
      n.elements_.push_back(std::move(e));
      ws();
      if (i_ < s_.size() && s_[i_] == ',') {
        ++i_;
        continue;
      }
      if (i_ < s_.size() && s_[i_] == ']') {
        ++i_;
        return true;
      }
      error_ = "expected ',' or ']'";
      return false;
    }
  }

  bool object(Node& n, int depth) {
    n.kind_ = Node::Kind::kObject;
    ++i_;
    ws();
    if (i_ < s_.size() && s_[i_] == '}') {
      ++i_;
      return true;
    }
    while (true) {
      ws();
      if (i_ >= s_.size() || s_[i_] != '"') {
        error_ = "expected member name";
        return false;
      }
      std::string key;
      if (!string(key)) return false;
      for (const auto& m : n.members_) {
        if (m.first == key) {
          error_ = "duplicate key \"" + key + "\"";
          return false;
        }
      }
      ws();
      if (i_ >= s_.size() || s_[i_] != ':') {
        error_ = "expected ':'";
        return false;
      }
      ++i_;
      Node v;
      if (!value(v, depth + 1)) return false;
      n.members_.emplace_back(std::move(key), std::move(v));
      ws();
      if (i_ < s_.size() && s_[i_] == ',') {
        ++i_;
        continue;
      }
      if (i_ < s_.size() && s_[i_] == '}') {
        ++i_;
        return true;
      }
      error_ = "expected ',' or '}'";
      return false;
    }
  }

  std::string_view s_;
  std::size_t i_ = 0;
  std::string error_;
};

Result<Node> parse(std::string_view text) { return Parser(text).document(); }

Result<std::string> readFile(const std::string& path) {
  std::ifstream in(path, std::ios::binary);
  if (!in) return makeError(ErrorCode::kNotFound, "cannot open " + path);
  std::ostringstream ss;
  ss << in.rdbuf();
  if (in.bad()) return makeError(ErrorCode::kIo, "error reading " + path);
  return ss.str();
}

}  // namespace cam::tools::json
