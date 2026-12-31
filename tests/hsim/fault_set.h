// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
//
// hsim fault-injection and clean sets (task V9): loads tests/hsim/manifest.json, the V7 machine
// and job files it names (fixtures/hsim, docs/formats/hsim-setup.md), and runs a program through
// the product pipeline, composed exactly as the web app composes it (app/core_api/web/hsim_api.cc):
// the V7 pre-run checks, then the V1/V6 interpreter with the V7 simulation inputs, then the V4
// machine simulation (simulateOnMachine) with the FCL CollisionWorld and default SimOptions.
// runProgramOnMachine composes the same steps but folds pre-run and interpreter issues into
// cannot_verify; the runner keeps their kinds (V7 issueKindName, interpreter RefusalKind) so a
// case can pin them. tests/fault_injection/machine cross-checks the verdict against
// runProgramOnMachine.
//
// Contract:
// - Loading is strict: unknown keys, missing fields, unknown issue kinds or card names, and a
//   `lineText` that does not appear on the stated program line are errors, so a manifest edit
//   cannot silently weaken a case. The machine and job files go through the strict V7 readers.
// - A fault case is *available* when every entry of its `needs` is in kAvailableCards. Available
//   cases must be detected on their line; the others are pending and must say so.
// - runToday() reports what the pipeline says, as findings sorted by line then kind:
//     <V7 kind>       a pre-run issue (issueKindName(), e.g. "unknown_tool",
//                     "diameter_offset_not_tool"); line 0 for setup issues
//     <interpreter>   the interpreter stopped at a line; the kind comes from its RefusalKind
//                     (interpRefusalKind() below), never from the message text
//     <V4 kind>       a machine simulation issue, sim::machine::issueKindName() unchanged
//                     (machineFindings): cannot_verify, axis_overtravel, spindle_off_feed,
//                     rapid_into_stock, shank_contact, holder_contact, spindle_contact,
//                     fixture_contact, machine_contact, tool_length_mismatch, the V2 second
//                     check heightmap_*; near_miss and feed_over_limit are warnings
//     cannot_verify   also: the simulation inputs could not be built, the machine simulation
//                     failed, or it did not simulate every motion / did not verify without
//                     saying why (the runner adds one at line 0 so this can never read as clean)
// - A finding is a *warning* (Finding::warning) only for V4 warnings (near miss, feed over
//   limit). A clean case passes with warnings only; any other finding is a failure.
// - Deterministic: same files give identical findings.
#pragma once

#include <map>
#include <optional>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "engine/sim/interp/gcode_interpreter.h"
#include "engine/sim/machine/machine_sim.h"
#include "engine/sim/setup/prerun_check.h"
#include "engine/types/result.h"
#include "tests/hsim/hsim_json.h"

namespace cam::hsim {

// What `needs` may name: a card ("V4"), or a part of a card that has landed before the whole card
// ("V6.subprograms": M97/M98/M99 in the interpreter). Update when a card or a part lands.
// V3 (checkPostedProgram) is no longer linked: the runner uses V4, whose V2 height-map second
// check covers what V3 found (heightmap_* kinds). A case that names V3 is pending.
inline const std::vector<std::string> kAvailableCards = {"V1",
                                                         "V4",
                                                         "V7",
                                                         "V6.subprograms",
                                                         "V6.plane_words",
                                                         "V6.units",
                                                         "V6.length_comp",
                                                         "V6.comp_interference",
                                                         "V6.machine_home",
                                                         "V7.boring_shift",
                                                         "V7.circular_pocket_path",
                                                         "V7.offset_changes",
                                                         "V7.tool_change_xy",
                                                         "V4.boring_insert",
                                                         "V4.positioning_feed",
                                                         "V4.tool_changer"};
// Every card a case may name, and the card parts. Parts:
//   V6.comp_interference     a comp gouge (inside arc not larger than the comp radius, offset path
//                            reversing, no inside corner) is RefusalKind kCutterCompInterference
//                            (available; F11)
//   V6.machine_home          the interpreter places machine home after G28 in program coordinates
//                            (InterpOptions::homeWorkOffsets / homeG52AtStart from the job) and
//                            follows machine-file g28_cancels_length_offset (available; F14)
//   V7.boring_shift          machine-file g76_g77_shift (Setting 27) -> profile setting g76_g77_shift (available)
//   V7.circular_pocket_path  machine-file circular_pocket_path -> profile setting circular_pocket_path
//                            (available; F27, C09)
//   V7.offset_changes        machine-file coordinate_system (Setting 33), G10/G52/G92 enabled through
//                            buildSimulationInputs and applied by V4 (available)
//   V7.tool_change_xy        machine-file tool_change_xy -> V4's M06 X/Y move (SimOptions::toolChangeXY)
//                            (available; F14)
//   V4.boring_insert         V4 models a boring bar's one-sided insert (job boring_bars), oriented
//                            by M19 / the G76/G77 spindle stop, instead of a full round cutter
//                            (available; C10, F28, F35)
//   V4.positioning_feed      machine-file shop_rules.positioning_feed: V4 checks G1/G2/G3 at or above
//                            it as rapids against the stock (the Fusion post's G1 F300.) (available; F36)
//   V4.tool_changer          machine-file tool_changer: V4 checks the umbrella carousel, its slide and the
//                            tools hanging in it against table-side bodies at every M06 (available; F37)
inline const std::vector<std::string> kKnownCards = {"V1", "V2", "V3", "V4", "V5", "V6", "V7", "V8", "V9", "A4"};
inline const std::vector<std::string> kKnownCardParts = {
    "V6.subprograms",       "V6.plane_words",  "V6.units",          "V6.length_comp",
    "V6.comp_interference", "V6.machine_home", "V7.boring_shift",   "V7.circular_pocket_path",
    "V7.offset_changes",    "V7.tool_change_xy", "V4.boring_insert", "V4.positioning_feed",
    "V4.tool_changer"};

// Issue kinds the pipeline can report (see runToday).
inline const std::vector<std::string> kTodayKinds = {
    "program_error", "cannot_verify", "subprogram_not_found", "arc_plane_words", "units_mismatch",
    "comp_interference", "interpreter_warning",
    // V7 pre-run kinds (engine/sim/setup issueKindName).
    "machine_invalid", "machine_mismatch", "placeholder_data", "unsupported_profile", "unsupported_controller",
    "controller_profile", "format_version", "cycle_not_in_dialect", "register_not_in_profile", "unknown_tool",
    "tool_number_out_of_range", "flute_length_missing", "tool_geometry_missing", "missing_length_offset",
    "missing_diameter_offset", "length_offset_not_tool", "diameter_offset_not_tool", "missing_work_offset",
    "work_offset_outside_travel", "tool_length_mismatch", "program_scan", "g52_at_start_unset",
    "reference_tool_in_spindle", "spindle_speed_above_max",
    // V4 kinds (engine/sim/machine issueKindName); tool_length_mismatch is shared with V7.
    "axis_overtravel", "feed_over_limit", "spindle_off_feed", "rapid_into_stock", "shank_contact", "holder_contact",
    "spindle_contact", "fixture_contact", "machine_contact", "near_miss", "heightmap_rapid_into_stock",
    "heightmap_holder_contact", "heightmap_shank_contact", "tool_changer_contact"};
// Issue kinds the finished hsim reports that no linked card reports yet (provisional).
inline const std::vector<std::string> kFutureKinds = {"wrong_diameter_offset"};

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
  std::vector<std::string> bodies;  // contacts: each must be among the finding's bodies ("tool":
                                    // any tool part; spaces and underscores are the same)
  std::string axis;                 // axis_overtravel: must be the finding's axis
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
  bool warning = false;              // V4 warning (near_miss, feed_over_limit): not blocking
  std::vector<std::string> bodies;   // V4 contacts: moving body first
  std::vector<std::string> roles;    // sim::machine::bodyRoleName per body ("flutes", "spindle_body", ...)
  std::string axis;                  // V4 over-travel / feed: axis address
  // Machine file block_delete "either" only: the switch position the finding occurs in, "on",
  // "off", or "both" (found in both runs, or one run standing for both); "" for a fixed switch.
  std::string blockDelete;
  bool operator==(const Finding&) const = default;
};

// `readFile` maps a workspace path (e.g. "tests/hsim/manifest.json") to its contents, or "" if
// unreadable. Program paths in the manifest are relative to tests/hsim/; machine and job paths
// are workspace paths.
using FileReader = std::string (*)(const std::string& workspacePath);

Result<Manifest> loadManifest(const FileReader& readFile);
// Reads the machine and job files with the V7 readers.
// A version 4 machine file's controller profile, read through `readFile` from the path it names
// (relative to `machinePath`) and attached; a failure stays in the file (profileLoadError), and the
// pre-run check reports it. loadSetup calls it.
void attachProfile(const FileReader& readFile, const std::string& machinePath, sim::setup::MachineFile& machine);

// For tests that change a setting through the classic view (machine.profile, shop_rules): copies
// the view back into a version 4 file's controller_settings (the Haas classic setting names,
// v3_dialect.h), so the dialect compiled from them sees the change. Only settings the file
// already has are written. A version 3 file is left as it is (its dialect is the view).
void settingsFromClassicView(sim::setup::MachineFile& machine);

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
//   kToolLengthNoH (G43 with no H word) -> missing_length_offset (F09);
//   kCutterCompInterference (comp gouge alarm) -> comp_interference (F11);
//   every other kind (alarm, syntax, unsupported code or word, unused word, arc geometry, other
//     cutter comp refusals, subprogram flow, runaway) -> program_error.
// The message argument is unused (kept for the call sites).
std::string interpRefusalKind(sim::RefusalKind kind, const std::string& message);

// Runs the pipeline (V7 pre-run, V1/V6 interpreter, V4 machine simulation with FCL). With
// block_delete "either" it runs once per sim::setup::blockDeleteRuns position, as the web app
// does (ON then OFF when the program has "/" lines, else once as "both"): a finding of the OFF run
// equal to one of the ON run (kind, line, message, warning, bodies, roles, axis; each matched
// once) is listed once as "both"; every other finding carries its position.
std::vector<Finding> runToday(std::string_view program, const sim::setup::Setup& setup);

// The findings for a V4 result, one per issue, kinds by sim::machine::issueKindName. Pre-run and
// interpreter issues folded in by runProgramOnMachine come out as cannot_verify.
std::vector<Finding> machineFindings(const sim::machine::MachineSimResult& result);

// True if a finding matches the expectation: kind (or its alias; spindle_contact also accepts
// any non-warning contact with a spindle-link body, because V4 names a contact by what was hit),
// line, message text, bodies, and axis.
bool matches(const std::vector<Finding>& findings, const Expectation& e);

// True if any finding is not a warning (a clean case must have none).
bool hasBlocking(const std::vector<Finding>& findings);

std::string describe(const std::vector<Finding>& findings);

}  // namespace cam::hsim
