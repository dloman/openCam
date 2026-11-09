// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
#include "engine/cldata/json.h"

#include <charconv>
#include <cmath>
#include <cstdio>

namespace cam::cldata::json {
namespace {

void writeString(std::string& out, const std::string& s) {
  out += '"';
  for (unsigned char c : s) {
    switch (c) {
      case '"': out += "\\\""; break;
      case '\\': out += "\\\\"; break;
      case '\n': out += "\\n"; break;
      case '\r': out += "\\r"; break;
      case '\t': out += "\\t"; break;
      default:
        if (c < 0x20) {
          char buf[8];
          std::snprintf(buf, sizeof buf, "\\u%04x", c);
          out += buf;
        } else {
          out += static_cast<char>(c);
        }
    }
  }
  out += '"';
}

void writeValue(std::string& out, const Value& v) {
  if (std::holds_alternative<std::nullptr_t>(v.v)) out += "null";
  else if (v.isBool()) out += v.boolean() ? "true" : "false";
  else if (v.isNumber()) out += formatNumber(v.number());
  else if (v.isString()) writeString(out, v.string());
  else if (v.isArray()) {
    out += '[';
    bool first = true;
    for (const auto& e : v.array()) {
      if (!first) out += ',';
      first = false;
      writeValue(out, e);
    }
    out += ']';
  } else {
    out += '{';
    bool first = true;
    for (const auto& [k, e] : v.object()) {
      if (!first) out += ',';
      first = false;
      writeString(out, k);
      out += ':';
      writeValue(out, e);
    }
    out += '}';
  }
}

class Parser {
 public:
  explicit Parser(std::string_view s) : s_(s) {}

  Result<Value> parseDocument() {
    auto v = parseValue();
    if (!v.ok()) return v;
    skipWs();
    if (i_ != s_.size()) return fail("trailing characters");
    return v;
  }

 private:
  Error fail(const std::string& what) const {
    return makeError(ErrorCode::kParse, "json: " + what + " at offset " + std::to_string(i_));
  }
  void skipWs() {
    while (i_ < s_.size() && (s_[i_] == ' ' || s_[i_] == '\t' || s_[i_] == '\n' || s_[i_] == '\r')) ++i_;
  }
  bool consume(std::string_view lit) {
    if (s_.substr(i_, lit.size()) == lit) { i_ += lit.size(); return true; }
    return false;
  }

  Result<Value> parseValue() {
    if (++depth_ > 64) return fail("nesting too deep");
    skipWs();
    if (i_ >= s_.size()) return fail("unexpected end");
    Result<Value> r = fail("unexpected character");
    const char c = s_[i_];
    if (c == '{') r = parseObject();
    else if (c == '[') r = parseArray();
    else if (c == '"') {
      auto str = parseString();
      if (!str.ok()) r = str.error(); else r = Value(std::move(str).value());
    } else if (consume("true")) r = Value(true);
    else if (consume("false")) r = Value(false);
    else if (consume("null")) r = Value();
    else if (c == '-' || (c >= '0' && c <= '9')) r = parseNumber();
    --depth_;
    return r;
  }

  Result<Value> parseNumber() {
    double d = 0.0;
    const char* begin = s_.data() + i_;
    const char* end = s_.data() + s_.size();
    auto [ptr, ec] = std::from_chars(begin, end, d);
    if (ec != std::errc()) return fail("bad number");
    i_ += static_cast<std::size_t>(ptr - begin);
    return Value(d);
  }

  Result<std::string> parseString() {
    ++i_;  // opening quote
    std::string out;
    while (i_ < s_.size()) {
      const char c = s_[i_++];
      if (c == '"') return out;
      if (c != '\\') { out += c; continue; }
      if (i_ >= s_.size()) break;
      const char e = s_[i_++];
      switch (e) {
        case '"': out += '"'; break;
        case '\\': out += '\\'; break;
        case '/': out += '/'; break;
        case 'n': out += '\n'; break;
        case 'r': out += '\r'; break;
        case 't': out += '\t'; break;
        case 'b': out += '\b'; break;
        case 'f': out += '\f'; break;
        case 'u': {
          if (i_ + 4 > s_.size()) return fail("bad \\u escape");
          unsigned code = 0;
          auto [p, ec] = std::from_chars(s_.data() + i_, s_.data() + i_ + 4, code, 16);
          if (ec != std::errc() || p != s_.data() + i_ + 4) return fail("bad \\u escape");
          i_ += 4;
          if (code < 0x80) out += static_cast<char>(code);
          else if (code < 0x800) {
            out += static_cast<char>(0xC0 | (code >> 6));
            out += static_cast<char>(0x80 | (code & 0x3F));
          } else {
            out += static_cast<char>(0xE0 | (code >> 12));
            out += static_cast<char>(0x80 | ((code >> 6) & 0x3F));
            out += static_cast<char>(0x80 | (code & 0x3F));
          }
          break;
        }
        default: return fail("bad escape");
      }
    }
    return fail("unterminated string");
  }

  Result<Value> parseArray() {
    ++i_;
    Array a;
    skipWs();
    if (i_ < s_.size() && s_[i_] == ']') { ++i_; return Value(std::move(a)); }
    while (true) {
      auto v = parseValue();
      if (!v.ok()) return v;
      a.push_back(std::move(v).value());
      skipWs();
      if (i_ < s_.size() && s_[i_] == ',') { ++i_; continue; }
      if (i_ < s_.size() && s_[i_] == ']') { ++i_; return Value(std::move(a)); }
      return fail("expected , or ]");
    }
  }

  Result<Value> parseObject() {
    ++i_;
    Object o;
    skipWs();
    if (i_ < s_.size() && s_[i_] == '}') { ++i_; return Value(std::move(o)); }
    while (true) {
      skipWs();
      if (i_ >= s_.size() || s_[i_] != '"') return fail("expected key");
      auto k = parseString();
      if (!k.ok()) return k.error();
      skipWs();
      if (i_ >= s_.size() || s_[i_] != ':') return fail("expected :");
      ++i_;
      auto v = parseValue();
      if (!v.ok()) return v;
      o[k.value()] = std::move(v).value();
      skipWs();
      if (i_ < s_.size() && s_[i_] == ',') { ++i_; continue; }
      if (i_ < s_.size() && s_[i_] == '}') { ++i_; return Value(std::move(o)); }
      return fail("expected , or }");
    }
  }

  std::string_view s_;
  std::size_t i_ = 0;
  int depth_ = 0;
};

}  // namespace

std::string formatNumber(double d) {
  if (d == 0.0) return "0";  // normalizes -0 to 0 for deterministic output
  char buf[64];
  auto [ptr, ec] = std::to_chars(buf, buf + sizeof buf, d);
  if (ec != std::errc() || !std::isfinite(d)) return "null";
  return std::string(buf, ptr);
}

std::string write(const Value& value) {
  std::string out;
  writeValue(out, value);
  return out;
}

Result<Value> parse(std::string_view text) { return Parser(text).parseDocument(); }

}  // namespace cam::cldata::json
