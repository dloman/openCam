// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
//
// Interim event scan of the main program text (see program_events.h).
#include "engine/sim/cycle_time/program_events.h"

#include <algorithm>
#include <cctype>
#include <charconv>
#include <cmath>
#include <optional>
#include <utility>

namespace cam::sim::cycle_time {
namespace {

struct Word {
  char letter = 0;
  double value = 0.0;
  bool hasDecimal = false;
};

// Words of one line, comments and block-deleted lines removed. Unreadable text is skipped.
std::vector<Word> wordsOf(std::string_view raw, bool blockDelete) {
  std::string s;
  int paren = 0;
  for (char c : raw) {
    if (c == '(') { ++paren; continue; }
    if (c == ')') { if (paren > 0) --paren; continue; }
    if (paren) continue;
    if (c == ';') break;
    s += c;
  }
  std::size_t i = 0;
  while (i < s.size() && std::isspace(static_cast<unsigned char>(s[i]))) ++i;
  if (i < s.size() && s[i] == '/') {
    if (blockDelete) return {};
    ++i;
  }
  std::vector<Word> out;
  while (i < s.size()) {
    const char ch = static_cast<char>(std::toupper(static_cast<unsigned char>(s[i])));
    ++i;
    if (!std::isalpha(static_cast<unsigned char>(ch))) continue;
    while (i < s.size() && s[i] == ' ') ++i;
    std::size_t j = i;
    if (j < s.size() && (s[j] == '+' || s[j] == '-')) ++j;
    while (j < s.size() && (std::isdigit(static_cast<unsigned char>(s[j])) || s[j] == '.')) ++j;
    std::string num(s.substr(i, j - i));
    i = j;
    const bool dec = num.find('.') != std::string::npos;
    if (!num.empty() && num[0] == '+') num.erase(0, 1);
    if (!num.empty() && num.back() == '.') num += '0';
    if (!num.empty() && (num[0] == '.' || (num[0] == '-' && num.size() > 1 && num[1] == '.')))
      num.insert(num[0] == '-' ? 1 : 0, "0");
    double v = 0.0;
    auto [p, ec] = std::from_chars(num.data(), num.data() + num.size(), v);
    if (num.empty() || ec != std::errc() || p != num.data() + num.size()) continue;
    out.push_back(Word{ch, v, dec});
  }
  return out;
}

bool is(double v, int code) { return std::fabs(v - code) < 1e-9; }

}  // namespace

EventScan scanProgramEvents(std::string_view program, const std::vector<Motion>& motions,
                            const InterpOptions& options) {
  EventScan scan;
  // 1. Events in text order.
  std::vector<TimedEvent> found;
  int direction = 0;  // +1 M03, -1 M04, 0 stopped (text order)
  bool cycleDwellWarned = false, hasCalls = false;
  int line = 0;
  std::size_t pos = 0;
  while (pos <= program.size()) {
    std::size_t end = program.find('\n', pos);
    if (end == std::string_view::npos) end = program.size();
    std::string_view raw = program.substr(pos, end - pos);
    if (!raw.empty() && raw.back() == '\r') raw.remove_suffix(1);
    ++line;
    pos = end + 1;
    const std::vector<Word> words = wordsOf(raw, options.blockDelete);
    bool dwell = false, cycleDwell = false;
    std::optional<Word> pWord;
    std::vector<double> ms;
    for (const Word& w : words) {
      if (w.letter == 'G' && is(w.value, 4)) dwell = true;
      if (w.letter == 'G' && (is(w.value, 82) || is(w.value, 89))) cycleDwell = true;
      if (w.letter == 'P') pWord = w;
      if (w.letter == 'M') ms.push_back(w.value);
    }
    auto add = [&](EventKind k) {
      TimedEvent e;
      e.kind = k;
      e.line = line;
      e.program = options.mainProgramName;
      if (k == EventKind::kDwell && pWord) {
        e.dwellP = pWord->value;
        e.dwellPHasDecimal = pWord->hasDecimal;
      }
      found.push_back(e);
    };
    if (dwell) add(EventKind::kDwell);
    if (cycleDwell && pWord && !cycleDwellWarned) {
      scan.warnings.push_back("line " + std::to_string(line) +
                              ": G82/G89 dwell at the hole bottom is not timed (the interpreter does not report it yet)");
      cycleDwellWarned = true;
    }
    for (double m : ms) {
      if (is(m, 0)) add(EventKind::kProgramStop);
      else if (is(m, 1)) add(EventKind::kOptionalStop);
      else if (is(m, 8)) add(EventKind::kCoolantOn);
      else if (is(m, 3) || is(m, 4)) {
        const int dir = is(m, 3) ? 1 : -1;
        if (direction == -dir) add(EventKind::kSpindleReverse);
        direction = dir;
      } else if (is(m, 5)) {
        direction = 0;
      } else if (is(m, 97) || is(m, 98) || is(m, 99)) {
        hasCalls = true;
      }
    }
    if (end == program.size()) break;
  }

  // 2. Place each event before the first main-program motion at or after its line.
  std::size_t next = 0;
  int prevLine = 0;
  bool jumped = false;
  for (std::size_t i = 0; i < motions.size() && next < found.size(); ++i) {
    const Motion& m = motions[i];
    if (m.program != options.mainProgramName) continue;
    if (m.line < prevLine) jumped = true;
    prevLine = m.line;
    while (next < found.size() && found[next].line <= m.line) {
      found[next].beforeMotion = i;
      scan.events.push_back(found[next++]);
    }
  }
  for (; next < found.size(); ++next) {
    found[next].beforeMotion = motions.size();
    scan.events.push_back(found[next]);
  }
  if (!found.empty() && (jumped || hasCalls))
    scan.warnings.push_back("program uses M97/M98/M99: dwell, stop and coolant events are placed approximately "
                            "and counted once each; events inside M98 subprograms are not seen");
  return scan;
}

Result<ProgramEstimate> estimateProgram(std::string_view program, const InterpOptions& options,
                                        const CycleTimeModel& model, const CycleTimeInputs& inputs) {
  auto interp = interpret(program, options);
  if (!interp.ok()) return interp.error();
  ProgramEstimate out;
  out.interp = std::move(interp).value();
  EventScan scan = scanProgramEvents(program, out.interp.motions, options);
  CycleTimeInputs merged = inputs;
  merged.events = scan.events;
  merged.events.insert(merged.events.end(), inputs.events.begin(), inputs.events.end());
  std::stable_sort(merged.events.begin(), merged.events.end(),
                   [](const TimedEvent& a, const TimedEvent& b) { return a.beforeMotion < b.beforeMotion; });
  auto est = estimateCycleTime(out.interp.motions, model, merged);
  if (!est.ok()) return est.error();
  out.estimate = std::move(est).value();
  out.estimate.notes.insert(out.estimate.notes.end(), scan.warnings.begin(), scan.warnings.end());
  return out;
}

}  // namespace cam::sim::cycle_time
