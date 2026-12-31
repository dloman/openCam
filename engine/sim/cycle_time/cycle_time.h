// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
//
// Package V8: cycle-time estimate for hsim (decision 0009). Turns the interpreter's motions
// (engine/sim/interp) plus a few program events (dwells, stops, coolant) into run time: total,
// breakdown, per tool, and a start time for every motion so browser playback can show real time
// and run in accelerated time. Model and assumptions: docs/hsim/cycle-time.md.
//
// Contract
//   - Pure and deterministic: same inputs give the same numbers bit for bit. No I/O.
//   - Units: mm, mm/min for rates (as everywhere in the engine), mm/s^2 for accelerations,
//     seconds for times.
//   - Every value the shop has not measured is a STUB: an unset std::optional with a documented
//     default (the kDefault* constants below). The default is used only for the estimate, and
//     every stub the estimate actually consulted is listed in CycleTimeEstimate::stubsUsed so the
//     UI can say "estimate uses placeholder X". A stub that does not matter for the program (for
//     example the tool change time in a program with no tool change) is not listed.
//   - Settings read off the shop's control (docs/hsim/shop-haas-settings.md) are plain fields
//     whose defaults are the shop's values; they are not stubs.
//   - This is an estimate, not a safety check: nothing here decides whether a program may run.
#pragma once

#include <array>
#include <cstddef>
#include <map>
#include <optional>
#include <string>
#include <vector>

#include "engine/sim/interp/gcode_interpreter.h"
#include "engine/sim/setup/hsim_setup.h"
#include "engine/types/result.h"
#include "engine/types/vec.h"

namespace cam::sim::cycle_time {

// --- Stub defaults (used only when the model field is unset; listed in stubsUsed) ------------
// Classic Haas VF-series catalogue numbers where one exists; guesses otherwise. None of these is
// a measurement of the shop's machine.
inline constexpr double kDefaultRapidRate = 25400.0;        // mm/min (1000 in/min)
inline constexpr double kDefaultMaxFeed = 12700.0;          // mm/min (500 in/min)
inline constexpr double kDefaultAccel = 2500.0;             // mm/s^2 (about 0.25 g), guess
inline constexpr double kDefaultToolChangeSeconds = 4.2;    // M06 tool to tool, umbrella changer
inline constexpr double kDefaultSpindleStartSeconds = 2.0;  // M03/M04 from stop to speed
inline constexpr double kDefaultSpindleStopSeconds = 1.5;   // M05 to stop
inline constexpr double kDefaultSpindleSpeedChangeSeconds = 1.0;  // new S while running
inline constexpr double kDefaultSpindleReverseSeconds = 3.0;      // M03 <-> M04 while running
inline constexpr double kDefaultCoolantOnSeconds = 0.0;     // M08: control does not wait
inline constexpr double kDefaultStopSeconds = 0.0;          // M00 / M01 operator time
inline constexpr double kDefaultUnknownAxisDistance = 250.0;  // mm, move from/to an unknown position

// Axis order used by every per-axis array: X, Y, Z.
inline constexpr int kAxes = 3;

struct AxisModel {
  std::optional<double> rapidRate;   // mm/min, > 0 (G00 rate of this axis at 100 % override)
  std::optional<double> maxFeed;     // mm/min, > 0 (highest cutting feed of this axis)
  // mm/s^2, > 0; +infinity means "no acceleration limit" (ideal, for analysis and tests).
  std::optional<double> accel;
  // mm: distance assumed for a move whose start or end on this axis is unknown (first move of
  // the program, G28 return) when no MachineFrame is given. Stub; modelFromMachine sets half the
  // axis travel.
  std::optional<double> unknownDistance;
};

// How M00 / M01 count.
enum class StopHandling {
  kCountZero,      // zero seconds; the result reports how many stops there were
  kFixedSeconds,   // stopSeconds each (stub until the shop says what a stop costs)
};

struct CycleTimeModel {
  std::array<AxisModel, kAxes> axes;

  // Control and machine timing. All stubs.
  // M06 time, excluding the program's own moves (G28 etc. are motions) and the spindle start
  // after the change. Includes spindle stop and orient. Chip-to-chip time is
  // toolChangeSeconds + the Z return + spindleStartSeconds; see docs/hsim/cycle-time.md.
  std::optional<double> toolChangeSeconds;
  std::optional<double> spindleStartSeconds;
  std::optional<double> spindleStopSeconds;
  std::optional<double> spindleSpeedChangeSeconds;
  std::optional<double> spindleReverseSeconds;
  std::optional<double> coolantOnSeconds;
  // How G04 P without a decimal point is read (the dialect's dwell p_without_decimal).
  // kUnset: stub, read as milliseconds.
  setup::DwellPWithoutDecimal dwellPWithoutDecimal = setup::DwellPWithoutDecimal::kUnset;
  // The tool change's skip_same_tool (Haas Setting 49, the same value the machine model V4
  // follows) for kSameToolChange events: kOn: no time (the
  // control skips the M06); kOff: a full tool change; kUnset: timed as kOff (the longer estimate)
  // and listed in stubsUsed as "skip_same_tool_change".
  setup::OnOffSetting skipSameToolChange = setup::OnOffSetting::kUnset;
  StopHandling stopHandling = StopHandling::kCountZero;
  std::optional<double> stopSeconds;   // used only with kFixedSeconds
  // Optional Stop switch (machine file controller_profile.optional_stop) for M01: kOn: M01 is a
  // stop (timed as M00); kOff: no time; kUnset: timed as a stop (the longer estimate) and listed
  // in stubsUsed as "optional_stop" (only with kFixedSeconds: with kCountZero every stop is zero).
  setup::OnOffSetting optionalStop = setup::OnOffSetting::kUnset;

  // Operator overrides for the run.
  double rapidOverride = 1.0;          // (0, 1]: Haas rapid override 5/25/50/100 %
  double feedOverride = 1.0;           // (0, 2]: Haas feed override 10..200 %

  // Control settings (shop values as defaults, docs/hsim/shop-haas-settings.md).
  bool setting10LimitRapid50 = false;  // Setting 10: rapids limited to 50 %
  bool setting57ExactStopCannedXY = false;  // Setting 57: no effect here (rapids end at rest)
  double setting85MaxCornerRounding = 0.254;  // mm, Setting 85: junction deviation, >= 0
  double setting44MinFeedRadiusComp = 0.5;    // Setting 44: (0, 1], inside-arc feed floor in comp
  // True when the four settings above were not read off the shop's control for this machine
  // (modelFromMachine: the machine file has no keys for them). Their values are still used, and
  // each one the estimate consults is listed in stubsUsed ("setting_10_limit_rapid_50",
  // "setting_44_min_feed_radius_comp", "setting_85_max_corner_rounding"; Setting 57 changes
  // nothing here and is never listed).
  bool settingsAreStubs = false;
};

// Checks ranges (rates > 0, accelerations > 0 or +inf, times >= 0, override ranges above).
Status validate(const CycleTimeModel& model);

// Model from the machine file: rapid rate and max feed of the joints addressed X, Y, Z, half of
// each axis travel as the unknown-move distance, the dwell P reading, skip same tool and the
// optional stop switch from the dialect the file means (setup::machineDialect, codeParam: the
// dwell's p_without_decimal, the tool change's skip_same_tool, the optional stop's switch; a
// value whose setting is a placeholder counts as unset, and so does every one when the dialect
// does not compile, e.g. a version 4 file whose profile was not attached), and the
// file's "timing": axis_acceleration (per axis X, Y, Z), tool_change_seconds,
// spindle_start_seconds, spindle_stop_seconds. A value that is 0 ("not given") or listed in the
// file's placeholders ("timing.tool_change_seconds", "timing.axis_acceleration" for all three
// axes or "timing.axis_acceleration[i]" for one) stays unset (a stub). Spindle speed change and
// reverse, coolant and stop times have no key and stay stubs. Settings 10, 44, 57 and 85 have no
// key either: they keep the shop defaults and settingsAreStubs is set. kInvalidArgument if X, Y
// or Z is missing or not linear.
Result<CycleTimeModel> modelFromMachine(const setup::MachineFile& machine);

// --- Program events ----------------------------------------------------------------------------

enum class EventKind {
  kDwell,            // G04 P
  kProgramStop,      // M00
  kOptionalStop,     // M01
  kCoolantOn,        // M08
  kSpindleReverse,   // M03 <-> M04 while the spindle runs
  // M06 asking for the tool already in the spindle (spindle tool known; the motions show no tool
  // change). Timed per CycleTimeModel::skipSameToolChange: when the control runs it in full it
  // becomes a kToolChange in the result (plus a kSpindleStart if the spindle runs after it).
  kSameToolChange,
  // Derived from the motions by estimateCycleTime (do not pass these in CycleTimeInputs):
  kToolChange,       // the tool number changes between two motions
  kSpindleStart,     // spindle off -> on, or on after a tool change
  kSpindleStop,      // spindle on -> off
  kSpindleSpeedChange,  // S changes while the spindle runs
};

const char* eventKindName(EventKind kind);

// An event between motions: it happens after motion beforeMotion - 1 ends and before motion
// beforeMotion starts. beforeMotion == motions.size() means after the last motion.
struct TimedEvent {
  EventKind kind = EventKind::kDwell;
  std::size_t beforeMotion = 0;
  // kDwell: the P word as written and whether it had a decimal point.
  double dwellP = 0.0;
  bool dwellPHasDecimal = true;
  int line = 0;                  // source line, for reports
  std::string program;
};

// Positions in the machine frame, so moves from or to an unknown program position (first move,
// G28 return) get their true length. Machine X/Y/Z = program X/Y/Z + work offset, plus the tool
// length on Z (assumes H = T, shop Setting 15, and G43 active whenever a tool is loaded).
// G28 returns to machine zero.
struct MachineFrame {
  std::map<std::string, Vec3> workOffsets;   // "G54" -> machine coordinates of the WCS origin
  std::map<int, double> toolLengths;         // tool number -> H value (geometry + wear)
  Vec3 start;                                // machine position at program start (home: 0,0,0)
};

// From a job file: work offsets, and H register n as the length of tool n.
MachineFrame machineFrameFromJob(const setup::JobFile& job);

struct CycleTimeInputs {
  // Events not visible in the motions (kDwell, kProgramStop, kOptionalStop, kCoolantOn,
  // kSpindleReverse, kSameToolChange), sorted by beforeMotion (stable: same index keeps the given order).
  std::vector<TimedEvent> events;
  std::optional<MachineFrame> machineFrame;
  int initialTool = 0;           // tool in the spindle at program start (0: none / unknown)
};

// --- Result ---------------------------------------------------------------------------------

struct TimeBreakdown {
  double cutting = 0.0;          // G01/G02/G03 (and feed moves of canned cycles)
  double rapid = 0.0;            // G00 and G28
  double toolChange = 0.0;
  double dwell = 0.0;
  double other = 0.0;            // spindle start/stop/speed/reverse, coolant, M00/M01
  double total() const { return cutting + rapid + toolChange + dwell + other; }
};

struct ToolTime {
  int tool = 0;
  TimeBreakdown breakdown;       // breakdown.total() is the tool's time
};

struct MotionTiming {
  double start = 0.0;            // seconds from program start
  double duration = 0.0;
};

struct EventTiming {
  EventKind kind = EventKind::kDwell;
  std::size_t beforeMotion = 0;
  double start = 0.0;
  double duration = 0.0;
  int tool = 0;
  int line = 0;
  std::string program;
};

// A stub value the estimate used.
struct StubUse {
  std::string field;             // e.g. "tool_change_seconds", "axes.x.accel"
  double value = 0.0;            // the default that was used
  std::string unit;
  std::string note;
};

struct CycleTimeEstimate {
  double totalSeconds = 0.0;
  TimeBreakdown breakdown;
  std::vector<ToolTime> perTool;         // in order of first use
  std::vector<MotionTiming> motions;     // parallel to the input motions
  std::vector<EventTiming> events;       // in time order
  std::vector<StubUse> stubsUsed;        // sorted by field
  std::vector<std::string> notes;        // things counted as zero or approximated
  int toolChanges = 0;                   // kToolChange events (same-tool M06 timed in full included)
  int sameToolChangesSkipped = 0;        // kSameToolChange with skipSameToolChange kOn
  int programStops = 0;                  // M00 seen
  int optionalStops = 0;                 // M01 seen (timed unless optionalStop is kOff)
};

// Estimates the run time of `motions`. Errors (kInvalidArgument): invalid model, events out of
// range or unsorted or of a derived kind, feed moves without feed, a WCS missing from the
// machine frame, non-finite arc geometry.
Result<CycleTimeEstimate> estimateCycleTime(const std::vector<Motion>& motions,
                                            const CycleTimeModel& model,
                                            const CycleTimeInputs& inputs = {});

// Seconds into the program at which motion `index` has progressed `fraction` (0..1) of its
// duration: for playback clocks. Linear in time within a motion.
double timeAt(const CycleTimeEstimate& estimate, std::size_t index, double fraction);

}  // namespace cam::sim::cycle_time
