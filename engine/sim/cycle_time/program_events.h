// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
//
// Package V8: program events for the cycle-time estimate that the interpreter's motions do not
// carry (G04 dwells, M00, M01, M08, M03 <-> M04 reversal), and a one-call estimate of a program.
//
// Interim. The interpreter (V6) does not report these events yet, so this scans the main
// program's text and places each event before the first main-program motion that comes after it
// in the file. That is exact for programs that run top to bottom. With M97/M98/M99 jumps the
// placement is approximate (each event counts once, at the first motion past its line) and a
// warning says so; events inside M98 subprograms are not seen. Replace with interpreter events
// when V6 emits them (requested in tasks/V8.md).
#pragma once

#include <string>
#include <string_view>
#include <vector>

#include "engine/sim/cycle_time/cycle_time.h"
#include "engine/sim/interp/gcode_interpreter.h"
#include "engine/types/result.h"

namespace cam::sim::cycle_time {

struct EventScan {
  std::vector<TimedEvent> events;      // sorted by beforeMotion
  std::vector<std::string> warnings;
};

// `program` is the main program text that produced `motions` with `options` (only
// mainProgramName and blockDelete are read). Never fails: lines it cannot read are skipped (the
// interpreter has already accepted the program).
EventScan scanProgramEvents(std::string_view program, const std::vector<Motion>& motions,
                            const InterpOptions& options);

struct ProgramEstimate {
  InterpResult interp;
  CycleTimeEstimate estimate;          // scan warnings are appended to estimate.notes
};

// interpret() + scanProgramEvents() + estimateCycleTime(). Scanned events are merged with
// inputs.events (scanned first at equal indices). Interpreter errors are returned unchanged.
Result<ProgramEstimate> estimateProgram(std::string_view program, const InterpOptions& options,
                                        const CycleTimeModel& model,
                                        const CycleTimeInputs& inputs = {});

}  // namespace cam::sim::cycle_time
