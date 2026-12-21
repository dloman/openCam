// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
//
// hsim fault-injection and clean sets (task V9): loads tests/hsim/manifest.json and the
// provisional setup files (format in tests/hsim/README.md), and runs a program through the
// verification pipeline that exists today: the V1 interpreter, then V3 checkPostedProgram over
// the V2 height-map stock.
//
// Contract:
// - Loading is strict: unknown keys, missing fields, unknown issue kinds or card names, and a
//   `lineText` that does not appear on the stated program line are errors, so a manifest edit
//   cannot silently weaken a case.
// - A fault case is *available* when every card in its `needs` is in kAvailableCards. Available
//   cases must be detected on their line; the others are pending and must say so.
// - runToday() reports what today's pipeline says, as findings sorted by line then kind:
//     program_error   the interpreter stopped at a line (an alarm or an unsupported code)
//     cannot_verify   the check stopped (for example the height map cannot sweep the motion)
//                     or a motion could not be simulated
//     rapid_into_stock, holder_contact, unknown_tool   issues from checkPostedProgram
// - Deterministic: same files give identical findings.
#pragma once

#include <array>
#include <map>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include "engine/sim/interp/gcode_interpreter.h"
#include "engine/types/box.h"
#include "engine/types/result.h"
#include "engine/types/tool.h"
#include "tests/hsim/hsim_json.h"

namespace cam::hsim {

// Cards whose detection is linked into this test today. Update when a card lands.
inline const std::vector<std::string> kAvailableCards = {"V1", "V3"};
// Every card a case may name.
inline const std::vector<std::string> kKnownCards = {"V1", "V2", "V3", "V4", "V5", "V6", "V7", "V8", "V9", "A4"};
// Issue kinds today's pipeline can report (see runToday).
inline const std::vector<std::string> kTodayKinds = {"program_error", "cannot_verify", "rapid_into_stock",
                                                     "holder_contact", "unknown_tool"};
// Issue kinds the finished hsim reports (provisional vocabulary; today's kinds included).
inline const std::vector<std::string> kAllKinds = {
    "program_error",   "cannot_verify",    "rapid_into_stock",      "holder_contact",   "unknown_tool",
    "fixture_contact", "shank_contact",    "spindle_contact",       "axis_overtravel",  "missing_length_offset",
    "wrong_diameter_offset", "comp_interference", "spindle_off_feed", "units_mismatch",
    "subprogram_not_found",  "arc_plane_words"};

struct Expectation {
  std::string kind;
  int line = 0;
  std::string lineText;          // must appear on `line` of the program (checked at load)
  std::string messageContains;   // optional: finding message must contain this
  std::vector<std::string> bodies;  // informative for contact kinds (V4 will check them)
  std::string axis;                 // informative for axis_overtravel
};

struct FaultCase {
  std::string id, fault, title, program, setup, detectedBy, notes;
  std::vector<std::string> needs;
  Expectation expect;
  std::optional<Expectation> today;  // what today's pipeline must still report (fail closed)
  Json overrides;                    // object, empty when the case has none
  std::string programText;           // loaded
  bool available() const;
  std::vector<std::string> missingCards() const;
};

struct CleanCase {
  std::string id, title, program, setup;
  std::string programText;
};

struct SetupTool {
  int t = 0, h = 0, d = 0;
  std::string description;
  ToolAssembly assembly;
};

struct SetupFixture {
  std::string name, kind;
  Box3 box;
};

struct Setup {
  std::string path, description, units;
  Box3 travel;                                   // machine coordinates
  double spindleNoseDiameter = 0.0, spindleNoseLength = 0.0;
  sim::InterpOptions control;
  std::string diameterOffsetMode;                // "diameter" or "radius"
  std::map<std::string, std::array<double, 3>> workOffsets;
  std::map<int, double> lengthOffsets, diameterOffsets;
  Box3 stock;
  std::vector<SetupFixture> fixtures;
  std::vector<SetupTool> tools;
};

struct Manifest {
  std::vector<FaultCase> faults;
  std::vector<CleanCase> clean;
};

struct Finding {
  std::string kind;
  int line = 0;
  std::string message;
  bool operator==(const Finding&) const = default;
};

// `readFile` maps a workspace path (e.g. "tests/hsim/manifest.json") to its contents, or "" if
// unreadable. Program and setup paths in the manifest are relative to tests/hsim/.
using FileReader = std::string (*)(const std::string& workspacePath);

Result<Manifest> loadManifest(const FileReader& readFile);
Result<Setup> loadSetup(const FileReader& readFile, const std::string& relativePath);
// Applies a case's `overrides` (workOffsets, lengthOffsets, diameterOffsets) on top of a setup.
Result<Setup> loadSetupForCase(const FileReader& readFile, const FaultCase& c);

// Runs today's pipeline (V1 + V3 over the V2 height map) and returns its findings.
std::vector<Finding> runToday(std::string_view program, const Setup& setup);

// True if a finding matches the expectation's kind, line, and message text.
bool matches(const std::vector<Finding>& findings, const Expectation& e);

std::string describe(const std::vector<Finding>& findings);

}  // namespace cam::hsim
