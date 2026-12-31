// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
#include "engine/sim/machine/line_words.h"

#include <algorithm>
#include <cctype>
#include <charconv>
#include <cmath>

#include "engine/sim/interp/gcode_interpreter.h"

namespace cam::sim::machine {
namespace {

Error located(const std::string& program, int line, const std::string& msg) {
  return makeError(ErrorCode::kInvalidArgument,
                   (program.empty() ? "" : program + " ") + "line " + std::to_string(line) + ": " + msg);
}

Result<std::vector<std::optional<BlockWords>>> parseProgram(std::string_view text, const std::string& name,
                                                            bool blockDelete, std::string_view rotaryAddresses,
                                                            const controller::Dialect* dialect) {
  std::vector<std::optional<BlockWords>> out;
  int line = 0;
  std::size_t start = 0;
  while (start <= text.size()) {
    std::size_t end = text.find('\n', start);
    if (end == std::string_view::npos) end = text.size();
    std::string_view raw = text.substr(start, end - start);
    if (!raw.empty() && raw.back() == '\r') raw.remove_suffix(1);
    ++line;
    auto b = parseBlockLine(raw, line, blockDelete, name, rotaryAddresses, dialect);
    if (!b.ok()) return b.error();
    out.push_back(std::move(b).value());
    if (end == text.size()) break;
    start = end + 1;
  }
  return out;
}

// The dialect's block letters (lexical "letters"); nullopt when there is no dialect or they are unset.
std::optional<std::string> dialectLetters(const controller::Dialect* dialect) {
  if (!dialect) return std::nullopt;
  auto it = dialect->lexical.find("letters");
  if (it == dialect->lexical.end() || it->second.value.kind != controller::ParamValue::Kind::kText) return std::nullopt;
  return it->second.value.text;
}

}  // namespace

// Same rules as engine/sim/interp parseLine().
Result<std::optional<BlockWords>> parseBlockLine(std::string_view raw, int line, bool blockDelete,
                                                 const std::string& program, std::string_view rotaryAddresses,
                                                 const controller::Dialect* dialect) {
  // Rotary letters are read only for the addresses the caller names (the interpreter's
  // InterpOptions::rotaryAxes); anything else stays "unsupported word", as on a 3-axis machine.
  for (char c : rotaryAddresses)
    if (c != 'A' && c != 'B' && c != 'C')
      return located(program, line, std::string("'") + c + "' is not a rotary address (A, B or C)");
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
  // DPRNT[...] (engine/sim/interp findDprnt): serial output, no words of its own. Only what comes
  // before it is read; the interpreter decides whether the statement is modelled.
  if (auto dp = ::cam::sim::findDprnt(std::string_view(s).substr(i))) s.resize(i + dp->start);
  BlockWords b;
  b.line = line;
  const std::optional<std::string> letters = dialectLetters(dialect);
  while (i < s.size()) {
    const char ch = static_cast<char>(std::toupper(static_cast<unsigned char>(s[i])));
    if (std::isspace(static_cast<unsigned char>(ch))) { ++i; continue; }
    if (!letters)
      return located(program, line, "the controller profile's block letters are not set (lexical letters)");
    if (letters->find(ch) == std::string::npos && rotaryAddresses.find(ch) == std::string_view::npos)
      return located(program, line, std::string("unsupported word '") + s[i] + "'");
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
      if (b.get(ch)) return located(program, line, std::string("word '") + ch + "' given twice");
      b.words.push_back({ch, v});
    }
  }
  if (b.g.empty() && b.m.empty() && b.words.empty()) return std::optional<BlockWords>{};
  // What the codes mean (the dialect's entries; letters were checked against the dialect above,
  // so `dialect` is set here whenever the block has codes).
  for (const auto& [letter, values] : {std::pair<char, const std::vector<double>*>{'G', &b.g}, {'M', &b.m}})
    for (double v : *values)
      if (const controller::DialectCode* c = dialect->find(letter, v)) b.codes.push_back({c->code, c->behaviour, c});
  return std::optional<BlockWords>{std::move(b)};
}

const BlockCode* BlockWords::find(std::string_view behaviour) const {
  const bool family = !behaviour.empty() && behaviour.back() == '.';
  for (const BlockCode& c : codes)
    if (family ? c.behaviour.compare(0, behaviour.size(), behaviour) == 0 : c.behaviour == behaviour) return &c;
  return nullptr;
}
std::optional<double> BlockWords::get(char c) const {
  for (const auto& [letter, value] : words)
    if (letter == c) return value;
  return std::nullopt;
}

const BlockWords* ProgramLines::at(const std::string& program, int line) const {
  auto it = programs.find(program);
  if (it == programs.end() || line < 1 || static_cast<std::size_t>(line) > it->second.size()) return nullptr;
  const auto& b = it->second[static_cast<std::size_t>(line - 1)];
  return b ? &*b : nullptr;
}

int ProgramLines::lineCount(const std::string& program) const {
  auto it = programs.find(program);
  return it == programs.end() ? 0 : static_cast<int>(it->second.size());
}

Result<ProgramLines> readProgramLines(std::string_view mainText, const std::string& mainName,
                                      const std::map<int, std::string>& subprograms, bool blockDelete,
                                      std::string_view rotaryAddresses, const controller::Dialect* dialect) {
  ProgramLines out;
  auto main = parseProgram(mainText, mainName, blockDelete, rotaryAddresses, dialect);
  if (!main.ok()) return main.error();
  out.programs[mainName] = std::move(main).value();
  for (const auto& [number, text] : subprograms) {
    const std::string name = "O" + std::to_string(number);
    if (name == mainName)
      return makeError(ErrorCode::kInvalidArgument, "subprogram name " + name + " equals the main program name");
    auto sub = parseProgram(text, name, blockDelete, rotaryAddresses, dialect);
    if (!sub.ok()) return sub.error();
    out.programs[name] = std::move(sub).value();
  }
  return out;
}

}  // namespace cam::sim::machine
