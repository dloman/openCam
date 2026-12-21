// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
#include "engine/sim/machine/block_trace.h"

#include <algorithm>
#include <cctype>
#include <charconv>
#include <cmath>

namespace cam::sim::machine {
namespace {

Error located(const std::string& program, int line, const std::string& msg) {
  return makeError(ErrorCode::kInvalidArgument,
                   (program.empty() ? "" : program + " ") + "line " + std::to_string(line) + ": " + msg);
}

// Same rules as engine/sim/interp parseLine(). Returns nullopt for blank / skipped lines.
Result<std::optional<BlockWords>> parseLine(std::string_view raw, int line, bool blockDelete,
                                            const std::string& program) {
  std::string s;
  int paren = 0;
  for (char c : raw) {
    if (c == '(') { ++paren; continue; }
    if (c == ')') { if (paren == 0) return located(program, line, "unbalanced ')'"); --paren; continue; }
    if (paren) continue;
    if (c == ';') break;
    s += c;
  }
  if (paren) return located(program, line, "unterminated comment");
  std::size_t i = 0;
  while (i < s.size() && std::isspace(static_cast<unsigned char>(s[i]))) ++i;
  if (i < s.size() && s[i] == '%') return std::optional<BlockWords>{};
  if (i < s.size() && s[i] == '/') {
    if (blockDelete) return std::optional<BlockWords>{};
    ++i;
  }
  BlockWords b;
  b.line = line;
  static const std::string kLetters = "GMNOTSFHDLXYZIJKRQP";
  while (i < s.size()) {
    const char ch = static_cast<char>(std::toupper(static_cast<unsigned char>(s[i])));
    if (std::isspace(static_cast<unsigned char>(ch))) { ++i; continue; }
    if (kLetters.find(ch) == std::string::npos) return located(program, line, std::string("unsupported word '") + s[i] + "'");
    ++i;
    while (i < s.size() && s[i] == ' ') ++i;
    std::size_t j = i;
    if (j < s.size() && (s[j] == '+' || s[j] == '-')) ++j;
    while (j < s.size() && (std::isdigit(static_cast<unsigned char>(s[j])) || s[j] == '.')) ++j;
    if (j == i) return located(program, line, std::string("letter '") + ch + "' without a number");
    std::string num(s.substr(i, j - i));
    if (!num.empty() && num[0] == '+') num.erase(0, 1);
    if (!num.empty() && num.back() == '.') num += '0';
    if (!num.empty() && (num[0] == '.' || (num[0] == '-' && num.size() > 1 && num[1] == '.')))
      num.insert(num[0] == '-' ? 1 : 0, "0");
    double v = 0.0;
    auto [p, ec] = std::from_chars(num.data(), num.data() + num.size(), v);
    if (ec != std::errc() || p != num.data() + num.size()) return located(program, line, "bad number '" + num + "'");
    i = j;
    if (ch == 'G') b.g.push_back(v);
    else if (ch == 'M') b.m.push_back(v);
    else {
      if (b.words.count(ch)) return located(program, line, std::string("word '") + ch + "' given twice");
      b.words[ch] = v;
    }
  }
  if (b.g.empty() && b.m.empty() && b.words.empty()) return std::optional<BlockWords>{};
  return std::optional<BlockWords>{std::move(b)};
}

Result<std::vector<BlockWords>> parseProgram(std::string_view text, const std::string& name, bool blockDelete) {
  std::vector<BlockWords> out;
  int line = 0;
  std::size_t start = 0;
  while (start <= text.size()) {
    std::size_t end = text.find('\n', start);
    if (end == std::string_view::npos) end = text.size();
    std::string_view raw = text.substr(start, end - start);
    if (!raw.empty() && raw.back() == '\r') raw.remove_suffix(1);
    ++line;
    auto b = parseLine(raw, line, blockDelete, name);
    if (!b.ok()) return b.error();
    if (b.value()) out.push_back(std::move(*b.value()));
    if (end == text.size()) break;
    start = end + 1;
  }
  return out;
}

bool isInteger(double v) { return std::fabs(v - std::round(v)) < 1e-9 && std::fabs(v) < 1e9; }

}  // namespace

bool BlockWords::hasG(double code) const {
  return std::any_of(g.begin(), g.end(), [code](double v) { return std::lround(v * 10) == std::lround(code * 10); });
}
bool BlockWords::hasM(int code) const {
  return std::any_of(m.begin(), m.end(), [code](double v) { return std::lround(v) == code; });
}
std::optional<double> BlockWords::get(char c) const {
  auto it = words.find(c);
  if (it == words.end()) return std::nullopt;
  return it->second;
}

Result<BlockTrace> traceExecution(std::string_view mainText, const std::string& mainName,
                                  const std::map<int, std::string>& subprograms, bool blockDelete, int maxNesting,
                                  long long maxBlocks) {
  BlockTrace t;
  {
    auto main = parseProgram(mainText, mainName, blockDelete);
    if (!main.ok()) return main.error();
    t.programs[mainName] = std::move(main).value();
  }
  for (const auto& [number, text] : subprograms) {
    const std::string name = "O" + std::to_string(number);
    if (name == mainName) return makeError(ErrorCode::kInvalidArgument, "trace: subprogram name equals the main program name");
    auto sub = parseProgram(text, name, blockDelete);
    if (!sub.ok()) return sub.error();
    t.programs[name] = std::move(sub).value();
  }
  // Labels per program: N value -> block index (unique labels only; the interpreter rejects
  // duplicates that are called).
  auto findLabel = [&t](const std::string& program, long long n, std::size_t& index) {
    const auto& blocks = t.programs.at(program);
    int found = 0;
    for (std::size_t k = 0; k < blocks.size(); ++k)
      if (auto v = blocks[k].get('N'); v && isInteger(*v) && std::llround(*v) == n) {
        index = k;
        ++found;
      }
    return found == 1;
  };

  struct Frame {
    std::string caller;
    std::size_t returnIndex;
    std::string callee;
    std::size_t startIndex;
    int remaining;
  };
  std::vector<Frame> stack;
  std::string cur = mainName;
  std::size_t idx = 0;
  long long executed = 0;
  for (;;) {
    const auto& blocks = t.programs.at(cur);
    if (idx >= blocks.size()) {
      if (stack.empty()) break;
      return makeError(ErrorCode::kInvalidArgument, "trace: " + cur + " ends without M99");
    }
    const BlockWords& b = blocks[idx];
    ++idx;
    if (++executed > maxBlocks) return located(cur, b.line, "block limit reached");
    t.executed.push_back({cur, idx - 1});
    if (b.hasM(2) || b.hasM(30)) break;
    const bool call97 = b.hasM(97), call98 = b.hasM(98), ret = b.hasM(99);
    if (call97 || call98) {
      auto p = b.get('P');
      if (!p || !isInteger(*p) || *p <= 0) return located(cur, b.line, "M97/M98 without P");
      const double l = b.get('L').value_or(1.0);
      if (!isInteger(l) || l < 1) return located(cur, b.line, "bad L");
      if (static_cast<int>(stack.size()) >= maxNesting) return located(cur, b.line, "nesting too deep");
      std::string callee = cur;
      std::size_t start = 0;
      if (call97) {
        if (!findLabel(cur, std::llround(*p), start)) return located(cur, b.line, "M97 label not found once");
      } else {
        callee = "O" + std::to_string(std::llround(*p));
        if (!t.programs.count(callee)) return located(cur, b.line, "M98 program not supplied");
      }
      stack.push_back({cur, idx, callee, start, static_cast<int>(std::llround(l)) - 1});
      cur = callee;
      idx = start;
    } else if (ret) {
      if (stack.empty()) return located(cur, b.line, "M99 in the main program");
      Frame& f = stack.back();
      if (f.remaining > 0) {
        --f.remaining;
        idx = f.startIndex;
      } else {
        cur = f.caller;
        idx = f.returnIndex;
        stack.pop_back();
      }
    }
  }
  return t;
}

}  // namespace cam::sim::machine
