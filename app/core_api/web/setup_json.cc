// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
#include "app/core_api/web/setup_json.h"

#include <charconv>
#include <cmath>
#include <numbers>
#include <set>
#include <utility>
#include <vector>

namespace cam::hsim {
namespace {

// ---- Minimal strict JSON (RFC 8259 subset sufficient for setup files) ----

struct Value {
  enum class Kind { kNull, kBool, kNumber, kString, kArray, kObject } kind = Kind::kNull;
  bool boolean = false;
  double number = 0.0;
  std::string string;
  std::vector<Value> elements;
  std::vector<std::pair<std::string, Value>> members;  // file order
};

constexpr int kMaxDepth = 32;

class Parser {
 public:
  explicit Parser(std::string_view s) : s_(s) {}

  Result<Value> document() {
    auto v = value(0);
    if (!v.ok()) return v;
    ws();
    if (i_ != s_.size()) return fail("trailing characters after JSON value");
    return v;
  }

 private:
  Error fail(const std::string& msg) const {
    return makeError(ErrorCode::kParse, "setup JSON, offset " + std::to_string(i_) + ": " + msg);
  }
  void ws() {
    while (i_ < s_.size() && (s_[i_] == ' ' || s_[i_] == '\t' || s_[i_] == '\n' || s_[i_] == '\r')) ++i_;
  }
  bool literal(std::string_view word) {
    if (s_.substr(i_, word.size()) != word) return false;
    i_ += word.size();
    return true;
  }

  Result<Value> value(int depth) {
    if (depth > kMaxDepth) return fail("nesting too deep");
    ws();
    if (i_ >= s_.size()) return fail("unexpected end of input");
    Value v;
    const char c = s_[i_];
    if (c == '{') return object(depth);
    if (c == '[') return array(depth);
    if (c == '"') {
      auto str = string();
      if (!str.ok()) return str.error();
      v.kind = Value::Kind::kString;
      v.string = std::move(str).value();
      return v;
    }
    if (literal("true")) { v.kind = Value::Kind::kBool; v.boolean = true; return v; }
    if (literal("false")) { v.kind = Value::Kind::kBool; return v; }
    if (literal("null")) return v;
    return number();
  }

  Result<Value> number() {
    const std::size_t start = i_;
    if (i_ < s_.size() && s_[i_] == '-') ++i_;
    auto digits = [&] {
      const std::size_t d = i_;
      while (i_ < s_.size() && s_[i_] >= '0' && s_[i_] <= '9') ++i_;
      return i_ > d;
    };
    if (!digits()) return fail("invalid value");
    if (i_ < s_.size() && s_[i_] == '.') { ++i_; if (!digits()) return fail("invalid number"); }
    if (i_ < s_.size() && (s_[i_] == 'e' || s_[i_] == 'E')) {
      ++i_;
      if (i_ < s_.size() && (s_[i_] == '+' || s_[i_] == '-')) ++i_;
      if (!digits()) return fail("invalid number");
    }
    Value v;
    v.kind = Value::Kind::kNumber;
    const char* b = s_.data() + start;
    const char* e = s_.data() + i_;
    auto [p, ec] = std::from_chars(b, e, v.number);
    if (ec != std::errc() || p != e || !std::isfinite(v.number)) return fail("number out of range");
    return v;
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

  Result<std::uint32_t> hex4() {
    if (i_ + 4 > s_.size()) return fail("bad \\u escape");
    std::uint32_t cp = 0;
    auto [p, ec] = std::from_chars(s_.data() + i_, s_.data() + i_ + 4, cp, 16);
    if (ec != std::errc() || p != s_.data() + i_ + 4) return fail("bad \\u escape");
    i_ += 4;
    return cp;
  }

  Result<std::string> string() {
    ++i_;  // opening quote
    std::string out;
    while (true) {
      if (i_ >= s_.size()) return fail("unterminated string");
      const char c = s_[i_++];
      if (c == '"') return out;
      if (static_cast<unsigned char>(c) < 0x20) return fail("control character in string");
      if (c != '\\') { out += c; continue; }
      if (i_ >= s_.size()) return fail("unterminated string");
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
          auto cp = hex4();
          if (!cp.ok()) return cp.error();
          std::uint32_t code = cp.value();
          if (code >= 0xD800 && code <= 0xDBFF) {
            if (!literal("\\u")) return fail("unpaired surrogate");
            auto lo = hex4();
            if (!lo.ok()) return lo.error();
            if (lo.value() < 0xDC00 || lo.value() > 0xDFFF) return fail("unpaired surrogate");
            code = 0x10000 + ((code - 0xD800) << 10) + (lo.value() - 0xDC00);
          } else if (code >= 0xDC00 && code <= 0xDFFF) {
            return fail("unpaired surrogate");
          }
          appendUtf8(out, code);
          break;
        }
        default: return fail("bad escape");
      }
    }
  }

  Result<Value> array(int depth) {
    ++i_;
    Value v;
    v.kind = Value::Kind::kArray;
    ws();
    if (i_ < s_.size() && s_[i_] == ']') { ++i_; return v; }
    while (true) {
      auto e = value(depth + 1);
      if (!e.ok()) return e;
      v.elements.push_back(std::move(e).value());
      ws();
      if (i_ < s_.size() && s_[i_] == ',') { ++i_; continue; }
      if (i_ < s_.size() && s_[i_] == ']') { ++i_; return v; }
      return fail("expected ',' or ']'");
    }
  }

  Result<Value> object(int depth) {
    ++i_;
    Value v;
    v.kind = Value::Kind::kObject;
    std::set<std::string> seen;
    ws();
    if (i_ < s_.size() && s_[i_] == '}') { ++i_; return v; }
    while (true) {
      ws();
      if (i_ >= s_.size() || s_[i_] != '"') return fail("expected member name");
      auto key = string();
      if (!key.ok()) return key.error();
      if (!seen.insert(key.value()).second) return fail("duplicate key \"" + key.value() + "\"");
      ws();
      if (i_ >= s_.size() || s_[i_] != ':') return fail("expected ':'");
      ++i_;
      auto e = value(depth + 1);
      if (!e.ok()) return e;
      v.members.emplace_back(std::move(key).value(), std::move(e).value());
      ws();
      if (i_ < s_.size() && s_[i_] == ',') { ++i_; continue; }
      if (i_ < s_.size() && s_[i_] == '}') { ++i_; return v; }
      return fail("expected ',' or '}'");
    }
  }

  std::string_view s_;
  std::size_t i_ = 0;
};

// ---- Typed, strict field access ----

Error bad(const std::string& path, const std::string& msg) {
  return makeError(ErrorCode::kInvalidArgument, "setup: " + path + ": " + msg);
}

const Value* member(const Value& obj, std::string_view key) {
  for (const auto& [k, v] : obj.members)
    if (k == key) return &v;
  return nullptr;
}

Status onlyKeys(const Value& obj, const std::string& path, std::initializer_list<std::string_view> allowed) {
  for (const auto& [k, v] : obj.members) {
    bool ok = false;
    for (auto a : allowed) ok = ok || k == a;
    if (!ok) return bad(path, "unknown key \"" + k + "\"");
  }
  return Status::Ok();
}

Result<double> numberIn(const Value* v, const std::string& path, double lo, double hi) {
  if (!v) return bad(path, "missing");
  if (v->kind != Value::Kind::kNumber) return bad(path, "must be a number");
  if (!(v->number >= lo && v->number <= hi))
    return bad(path, "must be between " + std::to_string(lo) + " and " + std::to_string(hi));
  return v->number;
}

Result<Vec3> vec3(const Value* v, const std::string& path) {
  if (!v) return bad(path, "missing");
  if (v->kind != Value::Kind::kArray || v->elements.size() != 3) return bad(path, "must be [x, y, z]");
  Vec3 out;
  double* c[3] = {&out.x, &out.y, &out.z};
  for (int k = 0; k < 3; ++k) {
    auto n = numberIn(&v->elements[k], path + "[" + std::to_string(k) + "]", -1e6, 1e6);
    if (!n.ok()) return n.error();
    *c[k] = n.value();
  }
  return out;
}

constexpr double kMaxLength = 10000.0;  // mm; anything larger is a typo

Result<ToolAssembly> toolOf(const Value& t, const std::string& path, int* number) {
  if (t.kind != Value::Kind::kObject) return bad(path, "must be an object");
  if (auto st = onlyKeys(t, path, {"number", "shape", "diameter", "cornerRadius", "tipAngle", "fluteLength",
                                   "stickout", "holder", "description"});
      !st.ok())
    return st.error();
  auto n = numberIn(member(t, "number"), path + ".number", 0, 9999);
  if (!n.ok()) return n.error();
  if (n.value() != std::floor(n.value())) return bad(path + ".number", "must be an integer");
  *number = static_cast<int>(n.value());

  const Value* shape = member(t, "shape");
  if (!shape || shape->kind != Value::Kind::kString) return bad(path + ".shape", "missing or not a string");
  static const std::pair<std::string_view, CutterShape> kShapes[] = {
      {"flat", CutterShape::kFlat},   {"ball", CutterShape::kBall},          {"bull", CutterShape::kBull},
      {"drill", CutterShape::kDrill}, {"spot_drill", CutterShape::kSpotDrill}, {"chamfer", CutterShape::kChamfer},
      {"tap", CutterShape::kTap},
  };
  bool found = false;
  ToolAssembly a;
  for (auto [name, s] : kShapes)
    if (shape->string == name) { a.cutter.shape = s; found = true; }
  if (!found) return bad(path + ".shape", "unknown shape \"" + shape->string + "\"");

  auto d = numberIn(member(t, "diameter"), path + ".diameter", 0.01, 1000);
  if (!d.ok()) return d.error();
  a.cutter.diameter = d.value();
  a.cutter.shankDiameter = d.value();

  if (const Value* cr = member(t, "cornerRadius")) {
    auto r = numberIn(cr, path + ".cornerRadius", 0, d.value() / 2);
    if (!r.ok()) return r.error();
    a.cutter.cornerRadius = r.value();
  }
  if (a.cutter.shape == CutterShape::kBull && !(a.cutter.cornerRadius > 0))
    return bad(path + ".cornerRadius", "required (> 0) for a bull-nose tool");
  if (a.cutter.shape == CutterShape::kBall) a.cutter.cornerRadius = d.value() / 2;

  const bool pointed = a.cutter.shape == CutterShape::kDrill || a.cutter.shape == CutterShape::kSpotDrill ||
                       a.cutter.shape == CutterShape::kChamfer;
  if (const Value* ta = member(t, "tipAngle")) {
    auto ang = numberIn(ta, path + ".tipAngle", 1, 179);
    if (!ang.ok()) return ang.error();
    a.cutter.tipAngle = ang.value() * std::numbers::pi / 180.0;
  } else if (pointed) {
    return bad(path + ".tipAngle", "required for drills, spot drills and chamfer tools");
  }

  auto fl = numberIn(member(t, "fluteLength"), path + ".fluteLength", 0.01, kMaxLength);
  if (!fl.ok()) return fl.error();
  a.cutter.fluteLength = fl.value();

  auto so = numberIn(member(t, "stickout"), path + ".stickout", 0.01, kMaxLength);
  if (!so.ok()) return so.error();
  a.stickOut = so.value();
  a.cutter.overallLength = so.value();

  const Value* h = member(t, "holder");
  if (!h || h->kind != Value::Kind::kObject) return bad(path + ".holder", "missing or not an object");
  if (auto st = onlyKeys(*h, path + ".holder", {"diameter", "length", "name"}); !st.ok()) return st.error();
  auto hd = numberIn(member(*h, "diameter"), path + ".holder.diameter", 0.01, 1000);
  if (!hd.ok()) return hd.error();
  auto hl = numberIn(member(*h, "length"), path + ".holder.length", 0.01, kMaxLength);
  if (!hl.ok()) return hl.error();
  if (const Value* nm = member(*h, "name")) {
    if (nm->kind != Value::Kind::kString) return bad(path + ".holder.name", "must be a string");
    a.holder.name = nm->string;
  }
  if (const Value* desc = member(t, "description"); desc && desc->kind != Value::Kind::kString)
    return bad(path + ".description", "must be a string");
  // Conservative cylinder from the holder nose (depth 0 below the gauge line is the top; the
  // profile runs from the gauge line down to the nose).
  a.holder.profile = {{hd.value() / 2, 0.0}, {hd.value() / 2, hl.value()}};
  a.gaugeLength = so.value() + hl.value();
  return a;
}

}  // namespace

Result<Setup> parseSetup(std::string_view json) {
  auto doc = Parser(json).document();
  if (!doc.ok()) return doc.error();
  const Value& root = doc.value();
  if (root.kind != Value::Kind::kObject) return bad("(root)", "must be an object");
  if (auto st = onlyKeys(root, "(root)", {"version", "wcs", "workOffset", "stock", "resolution", "tools"}); !st.ok())
    return st.error();

  auto ver = numberIn(member(root, "version"), "version", 1, 1);
  if (!ver.ok()) return bad("version", "must be 1");

  Setup s;
  if (const Value* w = member(root, "wcs")) {
    static const std::set<std::string> kWcs = {"G54", "G55", "G56", "G57", "G58", "G59"};
    if (w->kind != Value::Kind::kString || !kWcs.count(w->string)) return bad("wcs", "must be one of G54..G59");
    s.wcs = w->string;
  }
  auto off = vec3(member(root, "workOffset"), "workOffset");
  if (!off.ok()) return off.error();
  s.workOffset = off.value();

  const Value* stock = member(root, "stock");
  if (!stock || stock->kind != Value::Kind::kObject) return bad("stock", "missing or not an object");
  if (auto st = onlyKeys(*stock, "stock", {"min", "max"}); !st.ok()) return st.error();
  auto mn = vec3(member(*stock, "min"), "stock.min");
  if (!mn.ok()) return mn.error();
  auto mx = vec3(member(*stock, "max"), "stock.max");
  if (!mx.ok()) return mx.error();
  if (!(mx.value().x > mn.value().x && mx.value().y > mn.value().y && mx.value().z > mn.value().z))
    return bad("stock", "max must be greater than min on every axis");
  s.stock.min = mn.value();
  s.stock.max = mx.value();

  if (const Value* r = member(root, "resolution")) {
    auto res = numberIn(r, "resolution", 0.05, 10);
    if (!res.ok()) return res.error();
    s.resolution = res.value();
  }

  const Value* tools = member(root, "tools");
  if (!tools || tools->kind != Value::Kind::kArray) return bad("tools", "missing or not an array");
  for (std::size_t k = 0; k < tools->elements.size(); ++k) {
    const std::string path = "tools[" + std::to_string(k) + "]";
    int number = 0;
    auto a = toolOf(tools->elements[k], path, &number);
    if (!a.ok()) return a.error();
    if (!s.tools.emplace(number, std::move(a).value()).second)
      return bad(path + ".number", "tool T" + std::to_string(number) + " listed twice");
  }
  return s;
}

}  // namespace cam::hsim
