// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
//
// Program events from the interpreter's event stream (see program_events.h).
#include "engine/sim/cycle_time/program_events.h"

#include <algorithm>
#include <cmath>
#include <utility>

namespace cam::sim::cycle_time {

EventScan eventsFromInterpreter(const InterpResult& interp, int initialTool) {
  EventScan scan;
  int spindleTool = initialTool;  // tool loaded by the last M06 (0: not known)
  const std::size_t n = interp.motions.size();
  bool dwellWithoutP = false;
  for (const InterpEvent& e : interp.events) {
    TimedEvent t;
    t.beforeMotion = std::min(e.motionIndex, n);
    t.line = e.line;
    t.program = e.program;
    switch (e.kind) {
      case ::cam::sim::EventKind::kDwell:
        if (!std::isfinite(e.dwellP) || e.dwellP < 0) {
          dwellWithoutP = true;
          continue;
        }
        t.kind = EventKind::kDwell;
        t.dwellP = e.dwellP;
        t.dwellPHasDecimal = e.dwellPHasDecimal;
        break;
      case ::cam::sim::EventKind::kProgramStop: t.kind = EventKind::kProgramStop; break;
      case ::cam::sim::EventKind::kOptionalStop: t.kind = EventKind::kOptionalStop; break;
      case ::cam::sim::EventKind::kCoolant:
        if (e.behaviour != "coolant.flood_on") continue;   // the dialect's flood coolant on (M08 on a Haas)
        t.kind = EventKind::kCoolantOn;
        break;
      case ::cam::sim::EventKind::kSpindleReverse: t.kind = EventKind::kSpindleReverse; break;
      case ::cam::sim::EventKind::kToolChange: {
        // Same rule as the machine model (V4): same tool only when the spindle tool is known.
        const bool same = spindleTool != 0 && e.tool == spindleTool;
        spindleTool = e.tool;
        if (!same) continue;           // a real change: derived from the motions by V8
        t.kind = EventKind::kSameToolChange;
        break;
      }
      case ::cam::sim::EventKind::kSpindleOrient:
      case ::cam::sim::EventKind::kToolLengthOffset:
      case ::cam::sim::EventKind::kNote:
        continue;
    }
    scan.events.push_back(std::move(t));
  }
  // The interpreter emits in execution order, so this only guards the V8 precondition.
  std::stable_sort(scan.events.begin(), scan.events.end(),
                   [](const TimedEvent& a, const TimedEvent& b) { return a.beforeMotion < b.beforeMotion; });
  if (dwellWithoutP) scan.warnings.push_back("a dwell without a readable P word is counted as zero seconds");
  return scan;
}

Result<ProgramEstimate> estimateProgram(std::string_view program, const InterpOptions& options,
                                        const CycleTimeModel& model, const CycleTimeInputs& inputs) {
  auto interp = interpret(program, options);
  if (!interp.ok()) return interp.error();
  ProgramEstimate out;
  out.interp = std::move(interp).value();
  EventScan scan = eventsFromInterpreter(out.interp, inputs.initialTool);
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
