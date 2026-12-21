// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
//
// Package V4: the blocks of an NC program in the order the control executes them, with their
// words, so the machine model can follow what the interpreter's motions do not carry: tool
// changes (M06), tool length compensation (G43 H / G49), G90 / G91, and which axis words a
// block has (an axis the block does not name does not move on the machine).
//
// Narrow workaround (needed change, V1/V6 interpreter): sim::Motion does not carry the H
// register, G43/G49 state, the M06 events, G90/G91, or the axis words of its block. This trace
// re-reads the program text with the interpreter's tokenizer rules and replays only its program
// flow (M97, M98, M99 with L repeats, M02/M30, block delete, O words in subprograms) so the
// machine simulation can align each motion with the block that produced it. If the interpreter
// gains those Motion fields, this file can go.
//
// Contract
//   - Tokenizing follows engine/sim/interp: comments in ( ) and after ';', '%' lines, '/'
//     block delete per `blockDelete`, letters G M N O T S F H D L X Y Z I J K R Q P.
//   - Flow follows gcode_interpreter.cc: blocks run in file order; M97 P<n> [L<k>] calls label
//     N<n> in the running program, M98 P<n> [L<k>] calls program O<n>; M99 returns (repeating
//     while L is left); M02 / M30 end the run after their block. Errors (anything the
//     interpreter would have rejected) are kInvalidArgument with the program and line.
//   - Deterministic; no I/O.
#pragma once

#include <map>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include "engine/types/result.h"

namespace cam::sim::machine {

struct BlockWords {
  int line = 0;                      // 1-based line in its program
  std::vector<double> g;             // G codes as written (43, 91, 28, ...)
  std::vector<double> m;
  std::map<char, double> words;      // other letters
  bool hasG(double code) const;
  bool hasM(int code) const;
  std::optional<double> get(char c) const;
};

struct ExecutedBlock {
  std::string program;               // main program name or "O<n>"
  std::size_t index = 0;             // into BlockTrace::programs[program]
};

struct BlockTrace {
  std::map<std::string, std::vector<BlockWords>> programs;  // non-empty blocks per program
  std::vector<ExecutedBlock> executed;
  const BlockWords& block(const ExecutedBlock& e) const { return programs.at(e.program)[e.index]; }
};

// `subprograms`: O number -> text, as given to the interpreter (InterpOptions::subprograms).
Result<BlockTrace> traceExecution(std::string_view mainText, const std::string& mainName,
                                  const std::map<int, std::string>& subprograms, bool blockDelete,
                                  int maxNesting, long long maxBlocks);

}  // namespace cam::sim::machine
