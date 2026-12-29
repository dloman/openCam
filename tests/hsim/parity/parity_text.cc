// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
#include "tests/hsim/parity/parity_text.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <vector>

namespace cam::hsim::parity {
namespace {

// End of the quoted string starting at s[open] == '"': index one past the closing quote, or npos.
std::size_t endOfString(std::string_view s, std::size_t open) {
  for (std::size_t i = open + 1; i < s.size(); ++i) {
    if (s[i] == '\\') {
      ++i;
      continue;
    }
    if (s[i] == '"') return i + 1;
  }
  return std::string_view::npos;
}

std::vector<std::string_view> splitLines(std::string_view s) {
  std::vector<std::string_view> out;
  std::size_t start = 0;
  while (start < s.size()) {
    std::size_t end = s.find('\n', start);
    if (end == std::string_view::npos) end = s.size();
    out.push_back(s.substr(start, end - start));
    start = end + 1;
  }
  return out;
}

// Start index of the last quoted string of a dumpResult line (tokens are separated by single
// spaces; strings are quoted with escapes), or npos.
std::size_t lastStringStart(std::string_view line) {
  std::size_t last = std::string_view::npos;
  for (std::size_t i = 0; i < line.size(); ++i) {
    if (line[i] != '"') continue;
    const std::size_t end = endOfString(line, i);
    if (end == std::string_view::npos) return std::string_view::npos;
    last = i;
    i = end - 1;
  }
  return last;
}

}  // namespace

std::string quoted(std::string_view text) {
  std::string s = "\"";
  for (char c : text) {
    if (c == '"' || c == '\\') s += '\\';
    if (c == '\n') {
      s += "\\n";
      continue;
    }
    s += c;
  }
  return s + '"';
}

std::string messageToken(std::string_view message) { return "msg" + quoted(message); }

Line& Line::k(std::string_view key) {
  s_ += ' ';
  s_ += key;
  return *this;
}

Line& Line::d(double v) {
  char buf[64];
  if (std::isnan(v)) std::snprintf(buf, sizeof buf, "nan");
  else if (std::isinf(v)) std::snprintf(buf, sizeof buf, v > 0 ? "inf" : "-inf");
  else std::snprintf(buf, sizeof buf, "%a", v);
  return k(buf);
}

Line& Line::i(long long v) { return k(std::to_string(v)); }
Line& Line::t(std::string_view text) { return k(quoted(text)); }
Line& Line::m(std::string_view message) { return k(messageToken(message)); }

std::string maskMessages(std::string_view text) {
  std::string out;
  out.reserve(text.size());
  std::size_t i = 0;
  while (i < text.size()) {
    const std::size_t p = text.find("msg\"", i);
    if (p == std::string_view::npos) break;
    const std::size_t end = endOfString(text, p + 3);
    if (end == std::string_view::npos) break;  // unterminated: leave the rest unchanged
    out.append(text.substr(i, p - i));
    out += "msg\"*\"";
    i = end;
  }
  out.append(text.substr(i));
  return out;
}

std::string tagMachineDump(std::string_view dump, int noteKind) {
  const std::string notePrefix = "event " + std::to_string(noteKind) + " ";
  std::string out;
  out.reserve(dump.size() + dump.size() / 16);
  for (std::string_view line : splitLines(dump)) {
    const bool tag = line.starts_with("issue ") || line.starts_with("assume ") || line.starts_with("warning ") ||
                     line.starts_with(notePrefix);
    const std::size_t at = tag ? lastStringStart(line) : std::string_view::npos;
    if (at == std::string_view::npos) {
      out.append(line);
    } else {
      out.append(line.substr(0, at));
      out += "msg";
      out.append(line.substr(at));
    }
    out += '\n';
  }
  return out;
}

namespace {

class JsonLayout {
 public:
  JsonLayout(std::string_view s, const std::set<std::string, std::less<>>& keys) : s_(s), keys_(keys) {}

  bool run(std::string& out) {
    skipSpace();
    if (!value(0, false)) return false;
    skipSpace();
    if (pos_ != s_.size()) return false;
    out = std::move(out_);
    out += '\n';
    return true;
  }
  std::size_t pos() const { return pos_; }

 private:
  void skipSpace() {
    while (pos_ < s_.size() && (s_[pos_] == ' ' || s_[pos_] == '\n' || s_[pos_] == '\r' || s_[pos_] == '\t')) ++pos_;
  }
  void newline(int depth) {
    out_ += '\n';
    out_.append(static_cast<std::size_t>(depth) * 2, ' ');
  }
  bool string(bool message) {
    const std::size_t end = endOfString(s_, pos_);
    if (end == std::string_view::npos) return false;
    if (message) out_ += "msg";
    out_.append(s_.substr(pos_, end - pos_));
    pos_ = end;
    return true;
  }
  bool scalar() {
    const std::size_t start = pos_;
    while (pos_ < s_.size() && s_[pos_] != ',' && s_[pos_] != '}' && s_[pos_] != ']' && s_[pos_] != ' ' &&
           s_[pos_] != '\n')
      ++pos_;
    if (pos_ == start) return false;
    out_.append(s_.substr(start, pos_ - start));
    return true;
  }
  // Does the array starting at pos_ ('[') hold an object or an array as an element?
  bool arrayHoldsContainers() const {
    std::size_t i = pos_ + 1;
    while (i < s_.size() && (s_[i] == ' ' || s_[i] == '\n')) ++i;
    return i < s_.size() && (s_[i] == '{' || s_[i] == '[');
  }
  bool value(int depth, bool message) {
    skipSpace();
    if (pos_ >= s_.size()) return false;
    const char c = s_[pos_];
    if (c == '"') return string(message);
    if (c == '{') return object(depth);
    if (c == '[') return array(depth, message);
    return scalar();
  }
  bool object(int depth) {
    ++pos_;
    out_ += '{';
    skipSpace();
    if (pos_ < s_.size() && s_[pos_] == '}') {
      ++pos_;
      out_ += '}';
      return true;
    }
    for (;;) {
      skipSpace();
      if (pos_ >= s_.size() || s_[pos_] != '"') return false;
      newline(depth + 1);
      const std::size_t keyStart = pos_;
      if (!string(false)) return false;
      const std::string_view key = s_.substr(keyStart + 1, pos_ - keyStart - 2);
      skipSpace();
      if (pos_ >= s_.size() || s_[pos_] != ':') return false;
      ++pos_;
      out_ += ": ";
      if (!value(depth + 1, keys_.find(key) != keys_.end())) return false;
      skipSpace();
      if (pos_ >= s_.size()) return false;
      if (s_[pos_] == ',') {
        ++pos_;
        out_ += ',';
        continue;
      }
      if (s_[pos_] != '}') return false;
      ++pos_;
      newline(depth);
      out_ += '}';
      return true;
    }
  }
  bool array(int depth, bool message) {
    const bool multiline = arrayHoldsContainers();
    ++pos_;
    out_ += '[';
    skipSpace();
    if (pos_ < s_.size() && s_[pos_] == ']') {
      ++pos_;
      out_ += ']';
      return true;
    }
    for (bool first = true;; first = false) {
      if (multiline) newline(depth + 1);
      else if (!first) out_ += ' ';
      if (!value(depth + 1, message)) return false;
      skipSpace();
      if (pos_ >= s_.size()) return false;
      if (s_[pos_] == ',') {
        ++pos_;
        out_ += ',';
        continue;
      }
      if (s_[pos_] != ']') return false;
      ++pos_;
      if (multiline) newline(depth);
      out_ += ']';
      return true;
    }
  }

  std::string_view s_;
  const std::set<std::string, std::less<>>& keys_;
  std::size_t pos_ = 0;
  std::string out_;
};

}  // namespace

std::string layoutJson(std::string_view json, const std::set<std::string, std::less<>>& messageKeys) {
  JsonLayout l(json, messageKeys);
  std::string out;
  if (l.run(out)) return out;
  return "invalid JSON at byte " + std::to_string(l.pos()) + "\n" + std::string(json) + "\n";
}

std::string fnv1a64(std::string_view bytes) {
  std::uint64_t h = 0xcbf29ce484222325ULL;
  for (unsigned char c : bytes) {
    h ^= c;
    h *= 0x100000001b3ULL;
  }
  char buf[17];
  std::snprintf(buf, sizeof buf, "%016llx", static_cast<unsigned long long>(h));
  return buf;
}

std::string firstDifferences(std::string_view expected, std::string_view actual, int maxDiffs) {
  if (expected == actual) return "";
  const auto a = splitLines(expected);
  const auto b = splitLines(actual);
  std::string out = "expected " + std::to_string(a.size()) + " lines, actual " + std::to_string(b.size()) + " lines\n";
  int shown = 0;
  const std::size_t n = std::max(a.size(), b.size());
  auto clip = [](std::string_view s) {
    return std::string(s.size() > 400 ? s.substr(0, 400) : s) + (s.size() > 400 ? " ..." : "");
  };
  for (std::size_t i = 0; i < n && shown < maxDiffs; ++i) {
    const std::string_view x = i < a.size() ? a[i] : std::string_view("<end of file>");
    const std::string_view y = i < b.size() ? b[i] : std::string_view("<end of file>");
    if (x == y) continue;
    ++shown;
    out += "line " + std::to_string(i + 1) + ":\n  expected: " + clip(x) + "\n  actual:   " + clip(y) + "\n";
  }
  if (shown == 0) out += "(the texts differ only in a trailing newline)\n";
  return out;
}

}  // namespace cam::hsim::parity
