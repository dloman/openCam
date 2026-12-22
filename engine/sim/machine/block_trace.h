// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
//
// Package V4 (legacy): the blocks of an NC program in the order the control executes them.
//
// NOT USED BY THE MACHINE SIMULATION any more: machine_sim.cc follows the interpreter's per-motion
// state and event stream (sim::Motion fields, InterpResult::events / offsetChanges) and reads only
// single lines (line_words.h). This trace is kept because app/core_api/web/hsim_scene.cc still
// includes it to draw the machine timeline; delete it once the app reads
// MachineSimResult::sweptPaths instead (machine_sim.h).
//
// Contract
//   - Tokenizing as line_words.h (parseBlockLine).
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

#include "engine/sim/machine/line_words.h"
#include "engine/types/result.h"

namespace cam::sim::machine {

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
