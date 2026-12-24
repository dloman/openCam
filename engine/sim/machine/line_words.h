// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
//
// Package V4: the words of single NC program lines, read with the interpreter's tokenizer rules,
// for the two facts sim::Motion does not carry (needed change, V6 interpreter):
//   - which axis words (and their values) the motion's own block names: on the machine an axis
//     the block does not name does not move, and "G91 G28 Z0." goes through the current point;
//   - whether a block without motion between two motions holds G43 / G49 (tool length
//     compensation switched without a Z move).
// No program flow is replayed here: callers look up the (program, line) the interpreter reports
// on each motion and event, and scan line ranges only where the flow between two motions is
// plain sequential (machine_sim.cc).
//
// Contract
//   - Tokenizing follows engine/sim/interp: comments in ( ) and after ';', '%' lines, '/'
//     block delete per `blockDelete`, letters G M N O T S F H D L X Y Z I J K R Q P, plus A, B
//     and C only where `rotaryAddresses` names them (the interpreter's InterpOptions::rotaryAxes
//     keys; empty for a 3-axis machine, where A/B/C stay "unsupported word"), a DPRNT[...]
//     statement read as no words (sim::findDprnt). A line
//     the tokenizer cannot read is an error (kInvalidArgument with the program and line).
//   - Deterministic; no I/O.
#pragma once

#include <map>
#include <optional>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "engine/types/result.h"

namespace cam::sim::machine {

struct BlockWords {
  int line = 0;                      // 1-based line in its program
  std::vector<double> g;             // G codes as written (43, 91, 28, ...)
  std::vector<double> m;
  std::vector<std::pair<char, double>> words;   // other letters, in line order (each once)
  bool hasG(double code) const;
  bool hasM(int code) const;
  std::optional<double> get(char c) const;
};

// Words of one line (1-based `line` in `program`, for messages); nullopt for blank, '%',
// comment-only, and block-deleted lines.
// `rotaryAddresses`: e.g. "BC"; any letter other than A, B, C is kInvalidArgument.
Result<std::optional<BlockWords>> parseBlockLine(std::string_view raw, int line, bool blockDelete,
                                                 const std::string& program, std::string_view rotaryAddresses = {});

// Every line of the main program and its subprograms.
struct ProgramLines {
  // nullptr for a blank / skipped line, a line past the end, or an unknown program.
  const BlockWords* at(const std::string& program, int line) const;
  int lineCount(const std::string& program) const;   // 0 for an unknown program
  bool hasProgram(const std::string& program) const { return programs.count(program) > 0; }

  std::map<std::string, std::vector<std::optional<BlockWords>>> programs;  // index = line - 1
};

// `subprograms`: O number -> text, as given to the interpreter (InterpOptions::subprograms);
// they are named "O<n>" as in sim::Motion::program.
Result<ProgramLines> readProgramLines(std::string_view mainText, const std::string& mainName,
                                      const std::map<int, std::string>& subprograms, bool blockDelete,
                                      std::string_view rotaryAddresses = {});

}  // namespace cam::sim::machine
