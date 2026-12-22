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
//     <interpreter>   the interpreter stopped at a line; the kind comes from its RefusalKind
//                     (interpRefusalKind() below), never from the message text, except the one
//                     refinement listed there
//     cannot_verify   the check stopped (for example the height map cannot sweep the motion),
//                     a motion could not be simulated, or the simulation inputs could not be built
//     rapid_into_stock, holder_contact, unknown_tool   issues from checkPostedProgram
// - Deterministic: same files give identical findings.
#pragma once

#include <map>
#include <optional>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "engine/sim/interp/gcode_interpreter.h"
#include "engine/sim/setup/prerun_check.h"
#include "engine/types/result.h"
#include "tests/hsim/hsim_json.h"

namespace cam::hsim {

// What `needs` may name: a card ("V4"), or a part of a card that has landed before the whole card
// ("V6.subprograms": M97/M98/M99 in the interpreter). Update when a card or a part lands.
inline const std::vector<std::string> kAvailableCards = {"V1", "V3", "V7", "V6.subprograms", "V6.plane_words",
                                                         "V6.units", "V6.length_comp"};
// Every card a case may name, and the card parts. Parts not yet available:
//   V7.boring_shift          machine profile key for Haas Setting 27 -> InterpOptions::boringShift (G76/G77)
//   V7.circular_pocket_path  machine profile key for the G12/G13 path -> InterpOptions::circularPocketPath
//   V7.offset_changes        machine profile key for Setting 33 -> InterpOptions::coordinateSystem, and
//                            allowOffsetChanges set once V4 applies G10/G52/G92 (pre-run scan reads G10)
inline const std::vector<std::string> kKnownCards = {"V1", "V2", "V3", "V4", "V5", "V6", "V7", "V8", "V9", "A4"};
inline const std::vector<std::string> kKnownCardParts = {"V6.subprograms",    "V6.plane_words",
                                                         "V6.units",          "V6.length_comp",
                                                         "V7.boring_shift",   "V7.circular_pocket_path",
                                                         "V7.offset_changes"};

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
  std::string id, fault, title, program, job, machine, detectedBy, notes;  // machine: "" = manifest's
  std::vector<std::string> needs;
  Expectation expect;
  std::optional<Expectation> today;  // what today's pipeline must still report (fail closed)
  Json overrides;                    // object, empty when the case has none
  std::string programText;           // loaded
  bool available() const;
  std::vector<std::string> missingCards() const;
};

struct CleanCase {
  std::string id, title, program, job, machine, notes;
  std::vector<std::string> needs;    // empty: verifiable today
  std::optional<Expectation> today;  // pending clean case: what today's pipeline must still report
  std::string programText;
  bool available() const;
  std::vector<std::string> missingCards() const;
};

struct Manifest {
  std::string machine;               // workspace path of the default machine file; a case's own
                                     // `machine` (FaultCase/CleanCase::machine) replaces it
  std::vector<FaultCase> faults;
  // The manifest's one "clean" array, split at load so existing consumers keep their contract:
  //   clean       verifiable today on the manifest's machine (no `machine`, no pending `needs`);
  //               every consumer may run these with loadSetup(m.machine, c.job)
  //   cleanOther  cases with their own machine file or with `needs` not yet available; run them
  //               with loadSetupForCase and honour available()
  // allClean() gives both, in manifest order.
  std::vector<CleanCase> clean;
  std::vector<CleanCase> cleanOther;
  std::vector<const CleanCase*> allClean() const;
  std::vector<std::pair<bool, std::size_t>> cleanOrder_;  // set by loadManifest: (in clean, index)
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
Result<sim::setup::Setup> loadSetupForCase(const FileReader& readFile, const Manifest& m, const CleanCase& c);

// The manifest kind for an interpreter refusal. By RefusalKind:
//   kSubprogramNotFound -> subprogram_not_found, kArcPlaneWords -> arc_plane_words,
//   kUnitsMismatch -> units_mismatch;
//   kNeedsMachineSetting, kNotEnabled, kCannotVerify, kUnknownPosition -> cannot_verify (modelled
//     or recorded, but not checkable with today's inputs);
//   every other kind (alarm, syntax, unsupported code or word, unused word, arc geometry, cutter
//     comp, subprogram flow, runaway) -> program_error.
// One refinement, because the interpreter has no dedicated kind for it yet: kCannotVerify for
// "G43 without an H word" -> missing_length_offset (F09). Remove when V6 adds a RefusalKind.
std::string interpRefusalKind(sim::RefusalKind kind, const std::string& message);

// Runs today's pipeline (V7 pre-run, V1/V6 interpreter, V3 over the V2 height map).
std::vector<Finding> runToday(std::string_view program, const sim::setup::Setup& setup);

// True if a finding matches the expectation's kind (or its alias), line, and message text.
bool matches(const std::vector<Finding>& findings, const Expectation& e);

std::string describe(const std::vector<Finding>& findings);

}  // namespace cam::hsim
