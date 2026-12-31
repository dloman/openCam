// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
//
// Package V7: checks a loaded setup against the program before hsim runs it (tasks/V7.md
// "Validation"), and builds the interpreter options and tool assemblies from the setup.
//
// Fail closed (decision 0009 rule 1): every issue here is either an error (the run would crash
// or alarm, or the setup is wrong) or "cannot verify" (the check could not decide). A run may be
// reported "verified" only when prerunCheck() returns no issues.
//
//   ProgramUsage usage = scanRun(setup, mainText, "O1001", {{1000, subText}});
//   std::vector<Issue> issues = prerunCheck(setup, usage);
//   auto inputs = buildSimulationInputs(setup, subprogramTexts);
#pragma once

#include <map>
#include <string>
#include <string_view>
#include <vector>

#include "engine/sim/controller/dialect.h"
#include "engine/sim/interp/gcode_interpreter.h"
#include "engine/sim/setup/hsim_setup.h"
#include "engine/types/result.h"
#include "engine/types/tool.h"

namespace cam::sim::setup {

struct Setup {
  MachineFile machine;
  JobFile job;
};

// --- What the program uses ------------------------------------------------------------------

struct WordUse {
  std::string program;        // program name given to scanProgramUsage
  int line = 0;               // 1-based line in that program's text
  int value = 0;              // T, H, or D number
  int activeTool = 0;         // tool in the spindle at that block by file order; 0 = not known
};

struct WorkOffsetUse {
  std::string program;
  int line = 0;
  std::string code;           // "G54".."G59", "G154 P<n>"
};

struct ScanProblem {
  std::string program;
  int line = 0;
  std::string reason;
};

// A block that starts the spindle: the dialect's spindle.cw / spindle.ccw (M03 / M04), or a canned
// cycle that turns it: cycle.tap_rigid drives the spindle (G74 / G84), cycle.fine_bore and
// cycle.back_bore restart it after the oriented stop (G76 / G77).
struct SpindleStart {
  std::string program;
  int line = 0;
  std::string code;           // "M03", "M04", "G74", "G76", "G77", "G84"
  int activeTool = 0;         // tool in the spindle at that block by file order; 0 = not known
  int toolChangeLine = 0;     // line of the M06 that loaded activeTool in this program; 0 = not known
};

// An S word (spindle speed, rpm as written).
struct SpeedUse {
  std::string program;
  int line = 0;
  double rpm = 0.0;
};

struct ProgramUsage {
  std::vector<WordUse> toolCalls;        // every T word
  std::vector<WordUse> toolChanges;      // every M06: value = tool now in the spindle (0 = not known)
  std::vector<SpindleStart> spindleStarts;
  std::vector<SpeedUse> spindleSpeeds;   // every S word
  std::vector<WordUse> lengthOffsets;    // every non-zero H word
  std::vector<WordUse> diameterOffsets;  // every non-zero D word
  std::vector<WorkOffsetUse> workOffsets;
  std::vector<ScanProblem> problems;     // lines the scan could not read: "cannot verify"
  std::vector<WordUse> blockDeleteLines; // every block-delete line ('/' first after comments are
                                         // removed), whichever way the switch is; value 0
};

// Token-level scan of NC text for T, H, D and work offset words, tokenized as the interpreter
// does (comments in parentheses or after ';', '%' lines, block delete per `blockDelete`). What a
// G or M code means comes from `dialect` (RFC 0011 card C6; the names below are its behaviours,
// with the Haas classic codes in brackets): a code the dialect does not list, or lists as "unset"
// or "refuse", means nothing here (the interpreter refuses it). Without a dialect no code is read.
// The tool in the spindle follows T ... tool.change [M6] in file order (a tool change acts before a
// spindle start in the same block). It is unknown (0) at the start of every text (the control keeps
// whatever tool the last program left), again after program.end [M30, M2] or call.return [M99],
// because blocks after those run only from calls, and after every call.program / call.local_label
// [M98, M97] block, because the call may change the tool. Work offsets: wcs.select [G54-G59] its
// register, wcs.select_indexed [G154 P] its register for the word's value (outside the range: a
// problem, "G154 needs P1..P99"), wcs.alias_range [G110-G129] the register it names (G154 P1-P20).
// Macro syntax (#, [ ]) is a problem, and so is a decimal code the dialect does not list whose
// whole number is a work offset code it lists (G55.5). Offset changes [G10] are not: the machine
// model applies them (machine_sim.h).
ProgramUsage scanProgramUsage(std::string_view text, const std::string& program, bool blockDelete,
                              const controller::Dialect* dialect);
void mergeUsage(ProgramUsage& into, const ProgramUsage& more);

// Every text of a run: `mainText` named `mainName` and each subprogram "O<n>", scanned with the
// block delete switch of setup.machine.profile and the dialect the machine file means
// (machineDialect). When that dialect does not compile, no code is read; prerunCheck then reports
// controller_profile ("cannot verify").
ProgramUsage scanRun(const Setup& setup, std::string_view mainText, const std::string& mainName,
                     const std::map<int, std::string>& subprograms);

// --- Block delete positions -----------------------------------------------------------------

// One check of a program with the block delete switch in one position. kBoth: one run that stands
// for both positions, because the program texts have no block-delete line (the switch is ON in it;
// both positions run the same blocks).
enum class BlockDeleteRun { kOn, kOff, kBoth };

// The runs a program needs. A fixed switch (block_delete true / false): that position only.
// "either": {kOn, kOff} (always in this order) when `usage` (a scan of EVERY text that will run,
// main and subprograms) lists a block-delete line, else {kBoth}. "verified" needs every run to
// verify.
std::vector<BlockDeleteRun> blockDeleteRuns(const ControllerProfile& profile, const ProgramUsage& usage);

// The setup for one run: profile.blockDelete = the run's position, blockDeleteEither cleared.
Setup withBlockDelete(const Setup& setup, BlockDeleteRun run);

const char* blockDeleteRunName(BlockDeleteRun run);  // "on" | "off" | "both"

// --- Dialects hsim implements ----------------------------------------------------------------

// Version 3 machine files only. The G-code dialects a /3 file's "controller" value can select. A
// /3 file means the Haas classic profile, so this table has one row; no code compares the
// controller to a value anywhere else. A /3 machine whose controller has no row is refused before
// the run (unsupported_controller); a capabilities.cycles entry the row does not list is refused
// (cycle_not_in_dialect). A /4 file names its controller profile instead: the pre-run check
// compiles it (machineDialect, v3_dialect.h; controller_profile when it does not load) and holds
// capabilities.cycles against the profile's cycles (controller::checkPostCycles).
struct ImplementedDialect {
  ControllerFamily controller = ControllerFamily::kHaas;  // machine file "controller"
  std::string name;                   // for messages
  // Canned-cycle G codes the dialect implements, as written in capabilities.cycles ("G81").
  // Must match the interpreter's canned-cycle set (pinned by prerun_check_test).
  std::vector<std::string> cycles;
};

const std::vector<ImplementedDialect>& implementedDialects();
// nullptr when hsim implements no dialect for `controller`.
const ImplementedDialect* findImplementedDialect(ControllerFamily controller);

// --- Pre-run check --------------------------------------------------------------------------

// kWarning: legitimate but unusual (e.g. the reference tool loaded to indicate). Any pre-run
// issue, a warning included, keeps the run from being reported "verified".
enum class Severity { kError, kCannotVerify, kWarning };

enum class IssueKind {
  kMachineInvalid,            // validate() failed, or an STL body has no mesh
  kMachineMismatch,           // job.machineId != machine.id
  kPlaceholderData,           // the machine or job file has values that are not measured
  kUnsupportedProfile,        // a controller profile value the interpreter cannot honour
  kUnsupportedController,     // a /3 machine file's controller has no dialect hsim implements
  kControllerProfile,         // the machine's controller profile did not load or compile (RFC 0011)
  kFormatVersion,             // the file version cannot say what the run needs (a /3 rotary machine)
  kCycleNotInDialect,         // capabilities.cycles names a cycle the controller's dialect lacks
  kRegisterNotInProfile,      // a job work offset or H / D register the controller profile does not have
  kUnknownTool,               // T called by the program, not in the job
  kToolNumberOutOfRange,      // job tool number above the machine's tool capacity
  kFluteLengthMissing,        // tool without a flute length (non-flute contact needs it)
  kToolGeometryMissing,       // shank, overall length, stick-out, gauge length, or holder missing
  kMissingLengthOffset,       // H used, register not set or zero
  kMissingDiameterOffset,     // D used, register not set or zero
  kLengthOffsetNotTool,       // shop rule: H must equal the tool in the spindle
  kDiameterOffsetNotTool,     // shop rule: D must equal the tool in the spindle
  kToolLengthMismatch,        // H - S disagrees with the tool's gauge length (wrong H or S)
  kMissingWorkOffset,         // work offset used by the program, not in the job
  kWorkOffsetOutsideTravel,   // work offset X/Y, or Z0 with an H, outside machine travel; carries
                              // the line where the program first selects that work offset
  kProgramScan,               // the program scan could not read a line
  kG52AtStartUnset,           // the job does not say which G52 shift the control starts with
  kReferenceToolInSpindle,    // tool_length_reference kind reference_tool: the program loads the
                              // reference tool (a probe / indicator) and starts the spindle while
                              // it is in (error, on the starting block), or loads it without ever
                              // starting the spindle (warning, on the M06 block)
  kSpindleSpeedAboveMax,      // an S word above the machine's max_spindle_rpm (error, on that block)
};

struct Issue {
  Severity severity = Severity::kError;
  IssueKind kind = IssueKind::kMachineInvalid;
  std::string program;        // empty for setup-only issues
  int line = 0;               // 0 for setup-only issues
  std::string message;
};

const char* issueKindName(IssueKind kind);    // e.g. "unknown_tool"
const char* severityName(Severity severity);  // "error" | "cannot_verify" | "warning"

// Every issue, setup issues first (in the order of IssueKind), then program issues by program,
// line, and kind. Deterministic.
std::vector<Issue> prerunCheck(const Setup& setup, const ProgramUsage& usage);

// --- Simulation inputs ------------------------------------------------------------------------

struct SimulationInputs {
  InterpOptions options;                     // dialect with the profile values, D table
                                             // (geometry + wear), subprograms
  std::map<int, ToolAssembly> assemblies;    // T number -> cutter, shank, holder
};

// Builds what the interpreter and the machine model need. `subprogramTexts` must hold exactly
// the job's subprograms (O number -> text). Errors: kNotFound / kInvalidArgument when
// subprogram texts are missing or not listed in the job; kInvalidArgument when the profile's
// block_delete is "either" (blockDeleteEither: choose the position of each run with
// withBlockDelete first, see blockDeleteRuns).
//
// Profile -> InterpOptions::dialect: for a /3 file the Haas classic controller profile compiled with
// the file's controller_profile values (v3Dialect), for a /4 file the profile it names compiled with
// its controller_settings (machineDialect; the caller attached it with attachControllerProfile); an
// error there is returned ("controller profile '<path>' did not load: ..." for /4). The interpreter
// reads every setting from it. Machine rotary / rapid_path (/4) -> InterpOptions::rotaryAxes /
// rapidPath.
// Job -> InterpOptions: work offsets, G52 at start and H totals -> homeWorkOffsets /
// homeG52AtStart / homeLengthOffsets (program position of machine home after G28). allowOffsetChanges and
// allowMachineCoordinateMoves are true: the machine model (V4) places G53 moves and applies
// G10 / G52 / G92 changes (machine_sim.h).
Result<SimulationInputs> buildSimulationInputs(const Setup& setup,
                                               const std::map<int, std::string>& subprogramTexts);

}  // namespace cam::sim::setup
