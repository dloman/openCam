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
    auto b = parseBlockLine(raw, line, blockDelete, name);
    if (!b.ok()) return b.error();
    if (b.value()) out.push_back(std::move(*b.value()));
    if (end == text.size()) break;
    start = end + 1;
  }
  return out;
}

bool isInteger(double v) { return std::fabs(v - std::round(v)) < 1e-9 && std::fabs(v) < 1e9; }

}  // namespace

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
