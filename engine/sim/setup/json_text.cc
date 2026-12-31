// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
#include "engine/sim/setup/json_text.h"

#include <charconv>
#include <system_error>

#include "engine/types/units.h"

namespace cam::sim::setup::detail {

std::string number(double d) {
  if (d == 0.0) return "0";
  char buf[64];
  const auto r = std::to_chars(buf, buf + sizeof(buf), d);
  if (r.ec != std::errc()) return "0";  // unreachable for finite doubles
  return std::string(buf, r.ptr);
}

std::string degrees(double rad) {
  if (rad == 0.0) return "0";
  char buf[64];
  for (int precision = 1; precision <= 17; ++precision) {
    const auto r = std::to_chars(buf, buf + sizeof(buf), radToDeg(rad), std::chars_format::general, precision);
    if (r.ec != std::errc()) break;
    double back = 0.0;
    const auto p = std::from_chars(buf, r.ptr, back);
    // number(back), not buf: buf may be in exponent form ("-9e+01" at precision 1).
    if (p.ec == std::errc() && degToRad(back) == rad) return number(back);
  }
  return number(radToDeg(rad));  // no decimal reads back exactly: the nearest degrees
}

std::string quoted(const std::string& s) {
  static const char* kHex = "0123456789abcdef";
  std::string out = "\"";
  for (unsigned char c : s) {
    switch (c) {
      case '"': out += "\\\""; break;
      case '\\': out += "\\\\"; break;
      case '\n': out += "\\n"; break;
      case '\r': out += "\\r"; break;
      case '\t': out += "\\t"; break;
      default:
        if (c < 0x20) {
          out += "\\u00";
          out += kHex[c >> 4];
          out += kHex[c & 0xF];
        } else {
          out += static_cast<char>(c);
        }
    }
  }
  return out + "\"";
}

std::string vec(const Vec3& v) { return "[" + number(v.x) + ", " + number(v.y) + ", " + number(v.z) + "]"; }

std::string toText(const tools::json::Node& n) {
  using Kind = tools::json::Node::Kind;
  switch (n.kind()) {
    case Kind::kNull: return "null";
    case Kind::kBool: return n.boolean() ? "true" : "false";
    case Kind::kNumber: return number(n.number());
    case Kind::kString: return quoted(n.string());
    case Kind::kArray: {
      std::string out = "[";
      bool first = true;
      for (const auto& e : n.elements()) {
        if (!first) out += ",";
        first = false;
        out += toText(e);
      }
      return out + "]";
    }
    case Kind::kObject: {
      std::string out = "{";
      bool first = true;
      for (const auto& [k, v] : n.members()) {
        if (!first) out += ",";
        first = false;
        out += quoted(k) + ":" + toText(v);
      }
      n.markAllRead();
      return out + "}";
    }
  }
  return "null";
}

std::string remapToolField(const std::string& field, const std::vector<std::size_t>& toIndex) {
  static const std::string kPrefix = "tool_library.tools[";
  if (field.rfind(kPrefix, 0) != 0) return field;
  const std::size_t close = field.find(']', kPrefix.size());
  if (close == std::string::npos || close == kPrefix.size()) return field;
  std::size_t i = 0;
  const char* b = field.data() + kPrefix.size();
  const char* e = field.data() + close;
  auto [p, ec] = std::from_chars(b, e, i);
  if (ec != std::errc() || p != e || i >= toIndex.size() || toIndex[i] == std::string::npos) return field;
  return kPrefix + std::to_string(toIndex[i]) + field.substr(close);
}

}  // namespace cam::sim::setup::detail
