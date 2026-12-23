// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
//
// Deterministic JSON writing for the hsim C API (hsim_api.cc, hsim_scene.cc): shortest
// round-trip numbers (std::to_chars), no "-0", non-finite values as null, escaped strings.
#pragma once

#include <charconv>
#include <cmath>
#include <cstdio>
#include <string>
#include <string_view>

#include "engine/types/vec.h"

namespace cam::hsim::json {

inline void num(std::string& o, double v) {
  if (!std::isfinite(v)) { o += "null"; return; }
  if (v == 0.0) v = 0.0;  // no "-0"
  char buf[32];
  auto [p, ec] = std::to_chars(buf, buf + sizeof buf, v);
  o.append(buf, ec == std::errc() ? p : buf);
}

inline void str(std::string& o, std::string_view s) {
  o += '"';
  for (char c : s) {
    switch (c) {
      case '"': o += "\\\""; break;
      case '\\': o += "\\\\"; break;
      case '\n': o += "\\n"; break;
      case '\r': o += "\\r"; break;
      case '\t': o += "\\t"; break;
      default:
        if (static_cast<unsigned char>(c) < 0x20) {
          char buf[8];
          std::snprintf(buf, sizeof buf, "\\u%04x", c);
          o += buf;
        } else {
          o += c;
        }
    }
  }
  o += '"';
}

inline void vec(std::string& o, Vec3 v) {
  o += '[';
  num(o, v.x); o += ','; num(o, v.y); o += ','; num(o, v.z);
  o += ']';
}

}  // namespace cam::hsim::json
