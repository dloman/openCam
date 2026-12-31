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
//     block delete per `blockDelete`, the letters of the dialect (lexical "letters"), plus A, B
//     and C only where `rotaryAddresses` names them (the interpreter's InterpOptions::rotaryAxes
//     keys; empty for a 3-axis machine, where A/B/C stay "unsupported word"), a DPRNT[...]
//     statement read as no words (sim::findDprnt). A line
//     the tokenizer cannot read is an error (kInvalidArgument with the program and line).
//   - What a G or M code means comes from the dialect (RFC 0011 card C6): each code the dialect
//     lists gives the block its behaviour (BlockWords::codes); a code it does not list gives none
//     (the interpreter refuses such a block, so the machine model never acts on it). Without a
//     dialect, or with its letters unset, nothing can be read: every line with words is an error.
//   - Deterministic; no I/O.
#pragma once

#include <map>
#include <optional>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "engine/sim/controller/dialect.h"
#include "engine/types/result.h"

namespace cam::sim::machine {

// A G or M code of a block that the dialect lists.
struct BlockCode {
  std::string code;                  // the dialect's canonical name ("G43", "M3")
  std::string behaviour;             // catalogue name ("length.positive"), "refuse" or "unset"
  const controller::DialectCode* entry = nullptr;   // in the dialect the lines were read with
};

struct BlockWords {
  int line = 0;                      // 1-based line in its program
  std::vector<double> g;             // G codes as written (43, 91, 28, ...)
  std::vector<double> m;
  std::vector<BlockCode> codes;      // the G and M codes the dialect lists, G codes first
  std::vector<std::pair<char, double>> words;   // other letters, in line order (each once)
  // The first code of the block with this behaviour (nullptr: none). A name ending in '.' matches
  // every behaviour of that family ("call." -> call.program, call.local_label, call.return).
  const BlockCode* find(std::string_view behaviour) const;
  bool has(std::string_view behaviour) const { return find(behaviour) != nullptr; }
  std::optional<double> get(char c) const;
};

// Words of one line (1-based `line` in `program`, for messages); nullopt for blank, '%',
// comment-only, and block-deleted lines.
// `rotaryAddresses`: e.g. "BC"; any letter other than A, B, C is kInvalidArgument.
// `dialect`: the interpreter's (InterpOptions::dialect); it must outlive the result.
Result<std::optional<BlockWords>> parseBlockLine(std::string_view raw, int line, bool blockDelete,
                                                 const std::string& program, std::string_view rotaryAddresses,
                                                 const controller::Dialect* dialect);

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
                                      std::string_view rotaryAddresses, const controller::Dialect* dialect);

}  // namespace cam::sim::machine
