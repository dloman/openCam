// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
//
// hsim C API, cycle time glue over V8. Estimate only; see hsim_cycle_time.h.
#include "app/core_api/web/hsim_cycle_time.h"

#include <algorithm>
#include <cmath>
#include <utility>

#include "app/core_api/web/json_write.h"
#include "engine/sim/cycle_time/program_events.h"

namespace cam::hsim {
namespace {

namespace ct = ::cam::sim::cycle_time;
using json::num;
using json::str;

void writeBreakdown(std::string& o, const ct::TimeBreakdown& b) {
  o += "{\"cutting\":";
  num(o, b.cutting);
  o += ",\"rapid\":";
  num(o, b.rapid);
  o += ",\"toolChange\":";
  num(o, b.toolChange);
  o += ",\"dwell\":";
  num(o, b.dwell);
  o += ",\"other\":";
  num(o, b.other);
  o += '}';
}

}  // namespace

CycleTimeSetup prepareCycleTime(const sim::setup::Setup& setup, const sim::InterpResult& interp) {
  CycleTimeSetup s;
  if (auto m = ct::modelFromMachine(setup.machine); m.ok()) {
    s.model = std::move(m).value();
  } else {
    s.notes.push_back("cycle-time model: " + m.error().message + "; every machine value is a V8 default");
  }
  s.inputs.machineFrame = ct::machineFrameFromJob(setup.job);
  s.inputs.initialTool = 0;   // spindle tool at cycle start: unknown / none

  // Events from the interpreter (V6), in execution order, subprograms included: dwells (G04 and
  // the G82/G89 hole-bottom dwell), M00, M01, M08, spindle reversals (M03 <-> M04 while running,
  // G84/G74 at the hole bottom and back at R), and same-tool M06 (timed per skip_same_tool_change).
  // V8 derives the other tool changes and spindle start/stop.
  ct::EventScan scan = ct::eventsFromInterpreter(interp);
  s.inputs.events = std::move(scan.events);
  s.notes.insert(s.notes.end(), scan.warnings.begin(), scan.warnings.end());
  if (s.model.settingsAreStubs)
    s.notes.push_back("Settings 10, 44, 57 and 85 are not in the machine file: the shop values are assumed "
                      "(listed as stubs where the estimate uses them)");
  return s;
}

CycleTimeRun runCycleTime(const std::vector<sim::Motion>& motions, const CycleTimeSetup& setup,
                          double rapidOverride, double feedOverride) {
  CycleTimeRun r;
  r.rapidOverride = rapidOverride;
  r.feedOverride = feedOverride;
  r.notes = setup.notes;
  ct::CycleTimeModel model = setup.model;
  model.rapidOverride = rapidOverride;
  model.feedOverride = feedOverride;
  auto est = ct::estimateCycleTime(motions, model, setup.inputs);
  if (!est.ok() && setup.inputs.machineFrame) {
    ct::CycleTimeInputs noFrame = setup.inputs;
    noFrame.machineFrame.reset();
    auto again = ct::estimateCycleTime(motions, model, noFrame);
    if (again.ok()) {
      r.notes.push_back("estimated without machine positions (" + est.error().message +
                        "): moves from unknown positions use the unknown-distance default");
      est = std::move(again);
    }
  }
  if (!est.ok()) {
    r.error = est.error().message;
    return r;
  }
  r.estimate = std::move(est).value();
  if (r.estimate.motions.size() != motions.size()) {
    r.error = "estimate does not cover every motion";
    return r;
  }
  r.available = true;
  return r;
}

std::string writeCycleTime(const CycleTimeRun& r) {
  std::string o = ",\"cycleTime\":{\"available\":";
  o += r.available ? "true" : "false";
  o += ",\"source\":\"V8 cycle-time estimate (engine/sim/cycle_time; docs/hsim/cycle-time.md)\"";
  o += ",\"events\":\"interpreter\",\"rapidOverride\":";
  num(o, r.rapidOverride);
  o += ",\"feedOverride\":";
  num(o, r.feedOverride);
  if (!r.available) {
    o += ",\"error\":";
    str(o, r.error);
  } else {
    const ct::CycleTimeEstimate& e = r.estimate;
    o += ",\"totalSeconds\":";
    num(o, e.totalSeconds);
    o += ",\"breakdown\":";
    writeBreakdown(o, e.breakdown);
    o += ",\"perTool\":[";
    for (std::size_t k = 0; k < e.perTool.size(); ++k) {
      if (k) o += ',';
      o += "{\"tool\":" + std::to_string(e.perTool[k].tool) + ",\"totalSeconds\":";
      num(o, e.perTool[k].breakdown.total());
      o += ",\"breakdown\":";
      writeBreakdown(o, e.perTool[k].breakdown);
      o += '}';
    }
    o += "],\"toolChanges\":" + std::to_string(e.toolChanges) +
         ",\"programStops\":" + std::to_string(e.programStops) +
         ",\"optionalStops\":" + std::to_string(e.optionalStops) + ",\"stubsUsed\":[";
    for (std::size_t k = 0; k < e.stubsUsed.size(); ++k) {
      const ct::StubUse& s = e.stubsUsed[k];
      if (k) o += ',';
      o += "{\"field\":";
      str(o, s.field);
      o += ",\"value\":";
      num(o, s.value);
      o += ",\"unit\":";
      str(o, s.unit);
      o += ",\"note\":";
      str(o, s.note);
      o += '}';
    }
    o += ']';
  }
  o += ",\"notes\":[";
  bool first = true;
  auto note = [&](const std::string& n) {
    if (!first) o += ',';
    first = false;
    str(o, n);
  };
  for (const std::string& n : r.notes) note(n);
  if (r.available)
    for (const std::string& n : r.estimate.notes) note(n);
  o += "]}";
  return o;
}

}  // namespace cam::hsim
