// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
//
// hsim C API, cycle time (task A4 over package V8, engine/sim/cycle_time): builds the V8 model and
// inputs from the V7 setup and the interpreter's result, runs the estimate (also again with
// operator overrides, hsim_retime), and writes the "cycleTime" JSON member.
//
// ESTIMATE ONLY. Nothing here decides "verified"; the playback clock of the browser uses the
// per-motion start and duration (hsim_scene.h maps the machine timeline onto them).
//
// Inputs to the estimate
//   - model: modelFromMachine(machine file): rates, travels, dwell P reading,
//     skip_same_tool_change (the setting V4 follows; unset times a same-tool M06 in full), and the file's
//     "timing" (axis acceleration, tool change seconds, spindle start / stop seconds). If that
//     fails (no linear X/Y/Z), every value is a V8 stub and a note says why. Values listed as
//     placeholders in the machine file stay stubs (V8 rule). Settings 10, 44, 57 and 85 have no
//     keys in the machine file: they keep V8's defaults, which are the shop's values
//     (docs/hsim/shop-haas-settings.md), and are listed as stubs where the estimate uses them.
//   - events: ct::eventsFromInterpreter(InterpResult) (program_events.h): G04 and hole-bottom
//     dwells, M00, M01, M08, spindle reversals (M03 <-> M04 while running, G84/G74); subprograms
//     included, and an M06 of the tool already in the spindle (kSameToolChange, V4's rule). Other
//     tool changes and spindle start/stop/speed changes are derived by V8 from the motions.
//   - machine frame: machineFrameFromJob(job) (work offsets, H register n as tool n's length).
//     If V8 refuses it (a work offset the job does not set), the estimate runs again without it
//     (moves from unknown positions then use the unknown-distance stub) and a note says so.
//
// Determinism: plain arithmetic in V8; no clocks, no unordered containers.
#pragma once

#include <string>
#include <vector>

#include "engine/sim/cycle_time/cycle_time.h"
#include "engine/sim/interp/gcode_interpreter.h"
#include "engine/sim/setup/prerun_check.h"

namespace cam::hsim {

// What the estimate needs besides the motions; kept between hsim_run and hsim_retime.
struct CycleTimeSetup {
  sim::cycle_time::CycleTimeModel model;   // overrides at 100 %
  sim::cycle_time::CycleTimeInputs inputs;
  std::vector<std::string> notes;          // how the inputs were made (fallbacks)
};

CycleTimeSetup prepareCycleTime(const sim::setup::Setup& setup, const sim::InterpResult& interp);

struct CycleTimeRun {
  bool available = false;
  std::string error;                       // when not available
  double rapidOverride = 1.0;              // (0, 1]
  double feedOverride = 1.0;               // (0, 2]
  sim::cycle_time::CycleTimeEstimate estimate;
  std::vector<std::string> notes;          // CycleTimeSetup notes + fallbacks of this run
};

// Runs V8 with the given overrides (fractions). Never throws; failures give available = false.
CycleTimeRun runCycleTime(const std::vector<sim::Motion>& motions, const CycleTimeSetup& setup,
                          double rapidOverride = 1.0, double feedOverride = 1.0);

// ",\"cycleTime\":{...}" (see hsim_api.h for the members).
std::string writeCycleTime(const CycleTimeRun& run);

}  // namespace cam::hsim
