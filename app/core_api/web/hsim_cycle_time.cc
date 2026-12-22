// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
//
// hsim C API, cycle time glue over V8. Estimate only; see hsim_cycle_time.h.
#include "app/core_api/web/hsim_cycle_time.h"

#include <algorithm>
#include <cmath>
#include <utility>

#include "app/core_api/web/json_write.h"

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

  // Events from the interpreter (V6), in execution order. motionIndex = motions before the event.
  const std::vector<sim::Motion>& motions = interp.motions;
  std::vector<ct::TimedEvent> events;
  bool dwellWithoutP = false;
  for (const sim::InterpEvent& e : interp.events) {
    ct::TimedEvent t;
    t.beforeMotion = std::min(e.motionIndex, motions.size());
    t.line = e.line;
    t.program = e.program;
    switch (e.kind) {
      case sim::EventKind::kDwell:
        if (!std::isfinite(e.dwellP) || e.dwellP < 0) {
          dwellWithoutP = true;
          continue;
        }
        t.kind = ct::EventKind::kDwell;
        t.dwellP = e.dwellP;
        t.dwellPHasDecimal = e.dwellPHasDecimal;
        break;
      case sim::EventKind::kProgramStop: t.kind = ct::EventKind::kProgramStop; break;
      case sim::EventKind::kOptionalStop: t.kind = ct::EventKind::kOptionalStop; break;
      case sim::EventKind::kCoolant:
        if (e.text != "M08") continue;
        t.kind = ct::EventKind::kCoolantOn;
        break;
      default:
        continue;   // tool changes are derived from the motions; orient and notes take no time here
    }
    events.push_back(std::move(t));
  }
  // Spindle reversal (M03 <-> M04 while running) between two motions.
  for (std::size_t i = 1; i < motions.size(); ++i) {
    const sim::Motion& a = motions[i - 1];
    const sim::Motion& b = motions[i];
    if (a.spindleOn && b.spindleOn && a.tool == b.tool && a.spindleDirection * b.spindleDirection < 0) {
      ct::TimedEvent t;
      t.kind = ct::EventKind::kSpindleReverse;
      t.beforeMotion = i;
      t.line = b.line;
      t.program = b.program;
      events.push_back(std::move(t));
    }
  }
  std::stable_sort(events.begin(), events.end(),
                   [](const ct::TimedEvent& x, const ct::TimedEvent& y) { return x.beforeMotion < y.beforeMotion; });
  s.inputs.events = std::move(events);
  if (dwellWithoutP) s.notes.push_back("a dwell without a readable P word is counted as zero seconds");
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
