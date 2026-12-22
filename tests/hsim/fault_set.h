// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
//
// hsim fault-injection and clean sets (task V9): loads tests/hsim/manifest.json, the V7 machine
// and job files it names (fixtures/hsim, docs/formats/hsim-setup.md), and runs a program through
// the verification pipeline that exists today: the V7 pre-run checks, then the V1/V6 interpreter
// with the V7 simulation inputs, then V3 checkPostedProgram over the V2 height-map stock.
//
// Contract:
// - Loading is strict: unknown keys, missing fields, unknown issue kinds or card names, and a
//   `lineText` that does not appear on the stated program line are errors, so a manifest edit
//   cannot silently weaken a case. The machine and job files go through the strict V7 readers.
// - A fault case is *available* when every entry of its `needs` is in kAvailableCards. Available
//   cases must be detected on their line; the others are pending and must say so.
// - runToday() reports what today's pipeline says, as findings sorted by line then kind:
//     <V7 kind>       a pre-run issue (issueKindName(), e.g. "unknown_tool",
//                     "diameter_offset_not_tool"); line 0 for setup issues
//     program_error   the interpreter stopped at a line (an alarm or an unsupported code)
//     subprogram_not_found  the interpreter stopped at an M98 whose program the job does not supply
//     arc_plane_words the interpreter stopped at an arc with a centre word outside its plane
//     units_mismatch  the interpreter stopped at G20 on a control set up in mm
//     cannot_verify   the check stopped (for example the height map cannot sweep the motion),
//                     a motion could not be simulated, or the simulation inputs could not be built
//     rapid_into_stock, holder_contact, unknown_tool   issues from checkPostedProgram
// - Deterministic: same files give identical findings.
#pragma once

#include <map>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include "engine/sim/setup/prerun_check.h"
#include "engine/types/result.h"
#include "tests/hsim/hsim_json.h"

namespace cam::hsim {

// What `needs` may name: a card ("V4"), or a part of a card that has landed before the whole card
// ("V6.subprograms": M97/M98/M99 in the interpreter). Update when a card or a part lands.
inline const std::vector<std::string> kAvailableCards = {"V1", "V3", "V7", "V6.subprograms", "V6.plane_words",
                                                         "V6.units"};
// Every card a case may name, and the card parts.
inline const std::vector<std::string> kKnownCards = {"V1", "V2", "V3", "V4", "V5", "V6", "V7", "V8", "V9", "A4"};
inline const std::vector<std::string> kKnownCardParts = {"V6.subprograms", "V6.plane_words", "V6.units"};

// Issue kinds today's pipeline can report (see runToday).
inline const std::vector<std::string> kTodayKinds = {
    "program_error", "cannot_verify", "rapid_into_stock", "holder_contact", "unknown_tool", "subprogram_not_found",
    "arc_plane_words", "units_mismatch",
    // V7 pre-run kinds (engine/sim/setup issueKindName); "unknown_tool" is shared with V3.
    "machine_invalid", "machine_mismatch", "placeholder_data", "unsupported_profile", "tool_number_out_of_range",
    "flute_length_missing", "tool_geometry_missing", "missing_length_offset", "missing_diameter_offset",
    "length_offset_not_tool", "diameter_offset_not_tool", "missing_work_offset", "work_offset_outside_travel",
    "tool_length_mismatch",
    "program_scan"};
// Issue kinds the finished hsim reports (provisional vocabulary; today's kinds included).
inline const std::vector<std::string> kFutureKinds = {
    "fixture_contact", "shank_contact", "spindle_contact", "axis_overtravel", "wrong_diameter_offset",
    "comp_interference", "spindle_off_feed", "units_mismatch", "arc_plane_words"};

// A manifest kind that today's pipeline reports under another name. Explicit so a reviewer sees
// every equivalence the runner accepts:
//   wrong_diameter_offset  <- diameter_offset_not_tool (V7 shop rule d_must_match_t: the D word
//                             differs from the tool in the spindle)
inline const std::map<std::string, std::string> kKindAliases = {
    {"wrong_diameter_offset", "diameter_offset_not_tool"}};

struct Expectation {
  std::string kind;
  int line = 0;                  // 0 only in `today`, for a setup issue (then no lineText)
  std::string lineText;          // must appear on `line` of the program (checked at load)
  std::string messageContains;   // optional: finding message must contain this
  std::vector<std::string> bodies;  // informative for contact kinds (V4 will check them)
  std::string axis;                 // informative for axis_overtravel
};

struct FaultCase {
  std::string id, fault, title, program, job, detectedBy, notes;
  std::vector<std::string> needs;
  Expectation expect;
  std::optional<Expectation> today;  // what today's pipeline must still report (fail closed)
  Json overrides;                    // object, empty when the case has none
  std::string programText;           // loaded
  bool available() const;
  std::vector<std::string> missingCards() const;
};

struct CleanCase {
  std::string id, title, program, job;
  std::string programText;
};

struct Manifest {
  std::string machine;               // workspace path of the machine file every case uses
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
// unreadable. Program paths in the manifest are relative to tests/hsim/; machine and job paths
// are workspace paths.
using FileReader = std::string (*)(const std::string& workspacePath);

Result<Manifest> loadManifest(const FileReader& readFile);
// Reads the machine and job files with the V7 readers.
Result<sim::setup::Setup> loadSetup(const FileReader& readFile, const std::string& machinePath,
                                    const std::string& jobPath);
// The case's setup with its `overrides` applied to the parsed job: workOffsets (code -> [x, y, z])
// and lengthOffsets / diameterOffsets (register -> geometry value; wear is kept). Only values the
// job already defines may be overridden.
Result<sim::setup::Setup> loadSetupForCase(const FileReader& readFile, const Manifest& m, const FaultCase& c);

// Runs today's pipeline (V7 pre-run, V1/V6 interpreter, V3 over the V2 height map).
std::vector<Finding> runToday(std::string_view program, const sim::setup::Setup& setup);

// True if a finding matches the expectation's kind (or its alias), line, and message text.
bool matches(const std::vector<Finding>& findings, const Expectation& e);

std::string describe(const std::vector<Finding>& findings);

}  // namespace cam::hsim
