// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
//
// Package V8: program events for the cycle-time estimate that the motions do not carry, taken
// from the interpreter's own event stream (InterpResult::events, V6), and a one-call estimate of
// a program.
//
// The interpreter reports every event in execution order with the number of motions before it,
// subprograms (M97/M98) and loops included, so placement is exact. Mapping (V6 -> V8):
//   kDwell (G04 P, and the hole-bottom dwell of G82/G89/G73/G76/G83) -> kDwell (P as written,
//     decimal point or not; the machine's dwell P reading decides the seconds);
//   kProgramStop (M00) -> kProgramStop; kOptionalStop (M01) -> kOptionalStop;
//   kCoolant from the dialect's coolant.flood_on (M08 on a Haas) -> kCoolantOn (other coolant codes
//     take no time here);
//   kSpindleReverse (M03 <-> M04 while running, G84/G74 at the hole bottom and back at R) ->
//     kSpindleReverse;
//   kToolChange: an M06 of the tool already in the spindle (spindle tool known: not 0, as the
//     machine model V4 decides it) -> kSameToolChange; every other M06 is not passed (V8 derives
//     tool changes from the motions); kSpindleOrient,
//     kToolLengthOffset, kNote: no time.
// The interim text scan of the main program (scanProgramEvents) is gone: it missed events in
// subprograms and placed events of jumping programs approximately.
#pragma once

#include <string>
#include <string_view>
#include <vector>

#include "engine/sim/cycle_time/cycle_time.h"
#include "engine/sim/interp/gcode_interpreter.h"
#include "engine/types/result.h"

namespace cam::sim::cycle_time {

struct EventScan {
  std::vector<TimedEvent> events;      // sorted by beforeMotion (execution order kept)
  std::vector<std::string> warnings;   // events that could not be used (counted as zero)
};

// Converts the interpreter's events (see the mapping above). Never fails: a dwell without a
// readable P is left out with a warning.
// `initialTool`: the tool in the spindle at program start (0: none / unknown), as
// CycleTimeInputs::initialTool.
EventScan eventsFromInterpreter(const InterpResult& interp, int initialTool = 0);

struct ProgramEstimate {
  InterpResult interp;
  CycleTimeEstimate estimate;          // conversion warnings are appended to estimate.notes
};

// interpret() + eventsFromInterpreter() + estimateCycleTime(). Interpreter events are merged
// with inputs.events (interpreter events first at equal indices). Interpreter errors are
// returned unchanged.
Result<ProgramEstimate> estimateProgram(std::string_view program, const InterpOptions& options,
                                        const CycleTimeModel& model,
                                        const CycleTimeInputs& inputs = {});

}  // namespace cam::sim::cycle_time
