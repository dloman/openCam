// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
#include "tests/hsim/hsim_json.h"

#include <charconv>

namespace cam::hsim {
namespace {

class Parser {
 public:
  explicit Parser(std::string_view t) : t_(t) {}

  Result<Json> document() {
    Json v;
    if (auto st = value(v, 0); !st.ok()) return st.error();
    skipSpace();
    if (i_ != t_.size()) return fail("trailing characters");
    return v;
  }

 private:
  static constexpr int kMaxDepth = 64;

  Error fail(const std::string& what) const {
    return makeError(ErrorCode::kParse, "json: " + what + " at offset " + std::to_string(i_));
  }
  void skipSpace() {
    while (i_ < t_.size() && (t_[i_] == ' ' || t_[i_] == '\t' || t_[i_] == '\n' || t_[i_] == '\r')) ++i_;
  }
  bool literal(std::string_view word) {
    if (t_.substr(i_, word.size()) != word) return false;
    i_ += word.size();
    return true;
  }

  Status value(Json& out, int depth) {
    if (depth > kMaxDepth) return fail("nesting too deep");
    skipSpace();
    if (i_ >= t_.size()) return fail("unexpected end");
    const char c = t_[i_];
    if (c == '{') return object(out, depth);
    if (c == '[') return array(out, depth);
    if (c == '"') { out.kind = Json::Kind::kString; return string(out.string); }
    if (literal("true")) { out.kind = Json::Kind::kBool; out.boolean = true; return Status::Ok(); }
    if (literal("false")) { out.kind = Json::Kind::kBool; out.boolean = false; return Status::Ok(); }
    if (literal("null")) { out.kind = Json::Kind::kNull; return Status::Ok(); }
    return number(out);
  }

  Status number(Json& out) {
    const std::size_t start = i_;
    if (i_ < t_.size() && t_[i_] == '-') ++i_;
    while (i_ < t_.size() && ((t_[i_] >= '0' && t_[i_] <= '9') || t_[i_] == '.' || t_[i_] == 'e' ||
                              t_[i_] == 'E' || t_[i_] == '+' || t_[i_] == '-'))
      ++i_;
    if (i_ == start) return fail("unexpected character");
    double v = 0.0;
    auto [p, ec] = std::from_chars(t_.data() + start, t_.data() + i_, v);
    if (ec != std::errc() || p != t_.data() + i_) return fail("bad number");
    out.kind = Json::Kind::kNumber;
    out.number = v;
    return Status::Ok();
  }

  Status string(std::string& out) {
    ++i_;  // opening quote
    while (i_ < t_.size()) {
      const char c = t_[i_++];
      if (c == '"') return Status::Ok();
      if (static_cast<unsigned char>(c) < 0x20) return fail("control character in string");
      if (c != '\\') { out += c; continue; }
      if (i_ >= t_.size()) break;
      const char e = t_[i_++];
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
          if (i_ + 4 > t_.size()) return fail("short \\u escape");
          unsigned code = 0;
          auto [p, ec] = std::from_chars(t_.data() + i_, t_.data() + i_ + 4, code, 16);
          if (ec != std::errc() || p != t_.data() + i_ + 4) return fail("bad \\u escape");
          if (code >= 0x80) return fail("non-ASCII \\u escape");
          out += static_cast<char>(code);
          i_ += 4;
          break;
        }
        default: return fail("bad escape");
      }
    }
    return fail("unterminated string");
  }

  Status array(Json& out, int depth) {
    out.kind = Json::Kind::kArray;
    ++i_;
    skipSpace();
    if (i_ < t_.size() && t_[i_] == ']') { ++i_; return Status::Ok(); }
    while (true) {
      Json e;
      if (auto st = value(e, depth + 1); !st.ok()) return st;
      out.elements.push_back(std::move(e));
      skipSpace();
      if (i_ < t_.size() && t_[i_] == ',') { ++i_; continue; }
      if (i_ < t_.size() && t_[i_] == ']') { ++i_; return Status::Ok(); }
      return fail("expected ',' or ']'");
    }
  }

  Status object(Json& out, int depth) {
    out.kind = Json::Kind::kObject;
    ++i_;
    skipSpace();
    if (i_ < t_.size() && t_[i_] == '}') { ++i_; return Status::Ok(); }
    while (true) {
      skipSpace();
      if (i_ >= t_.size() || t_[i_] != '"') return fail("expected member name");
      std::string key;
      if (auto st = string(key); !st.ok()) return st;
      if (out.find(key)) return fail("duplicate key '" + key + "'");
      skipSpace();
      if (i_ >= t_.size() || t_[i_] != ':') return fail("expected ':'");
      ++i_;
      Json v;
      if (auto st = value(v, depth + 1); !st.ok()) return st;
      out.members.emplace_back(std::move(key), std::move(v));
      skipSpace();
      if (i_ < t_.size() && t_[i_] == ',') { ++i_; continue; }
      if (i_ < t_.size() && t_[i_] == '}') { ++i_; return Status::Ok(); }
      return fail("expected ',' or '}'");
    }
  }

  std::string_view t_;
  std::size_t i_ = 0;
};

}  // namespace

const Json* Json::find(std::string_view key) const {
  for (const auto& [k, v] : members)
    if (k == key) return &v;
  return nullptr;
}

Result<Json> parseJson(std::string_view text) { return Parser(text).document(); }

}  // namespace cam::hsim
