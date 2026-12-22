// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
//
// Package V4, milestone 1: runs an interpreted NC program (V1/V6) on the machine model of the
// shop's 3-axis Haas (RFC 0007 tree, V7 setup) and checks every motion for axis travel, feed
// limits, and contact between machine bodies, the tool assembly, fixtures, and stock through
// the CollisionWorld port (RFC 0008). Safety-critical: decides whether hsim may say "verified".
//
// FAIL CLOSED (decision 0009 rule 1). The result is kVerified only if every interpreted motion
// was simulated and nothing was found. A motion that cannot be modelled exactly (or
// conservatively, as stated below) is a kCannotVerify issue carrying its program and line;
// never a silent pass. simulatedMotions must equal interpretedMotions, or the result is
// kCannotVerify.
//
// Machine state (what the control does, not what the program text shows)
//   - Axis positions are the control's machine coordinates (RFC 0007 joint values): for a
//     commanded axis, X = x + offset.x, Y = y + offset.y, Z = z + offset.z + H (H only while
//     G43 is active; the H value is the job's geometry + wear). An axis the block does not name
//     does not move. Offsets and H therefore change machine positions only on axes commanded
//     afterwards (assumption, see assumptions()).
//   - The physical tool hangs from the spindle gauge point by the tool's REAL gauge length
//     (ToolAssembly::gaugeLength), not by H: a wrong H puts the real tool where the control
//     sends it, which is what crashes.
//   - Part zero (where the stock and fixtures of the setup work offset sit) depends on how the
//     shop measured H (JobFile::toolLengthReference). H = S + L, with L the real gauge length
//     and S = 0 for "tool_length" or the machine Z of the setter top for "table_setter" (tool
//     lengths touched off on a setter mounted on the table; G54 Z measured from the setter
//     top). The control puts the gauge line at Zprog + offset.z + H, so the real tip is at
//     Zprog + offset.z + S: part zero is where the gauge point stands at machine
//     (offset.x, offset.y, offset.z + S). Same formula for every work offset. With S = 0 this
//     is the old H = L rule.
//   - Tool length check: at every G43 H with a known spindle tool, H - S must equal its gauge
//     length within JobFile::lengthCheckTolerance, else kToolLengthMismatch (error, with both
//     numbers). V7's pre-run check reports the same before the run.
//   - Program start: every axis position is unknown (the control is wherever the last program
//     left it) unless SimOptions::initialPosition is set, and no tool is known.
//   - M06: Z moves to tool_change_position.z with the old tool (simulated as a rapid; skipped
//     with a stated assumption while the start position is unknown), then X/Y as
//     SimOptions::toolChangeXY says. The tool bodies are swapped and the stock is refreshed.
//     M06 asking for the tool already in the spindle (spindle tool known) follows Haas
//     Setting 49 (controller profile skip_same_tool_change): ON, nothing moves; OFF, the full
//     move above; unset, the move is swept in case it happens and Z is unknown afterwards.
//   - G28 (Haas: return to machine zero): rapid to the intermediate point (G91: current plus
//     the increment; G90: work coordinates), then the named axes to joint value 0. G28 with no
//     axis word is "cannot verify" (the interpreter does not home there).
//   - Motions that depend on where the interpreter thinks the tool is (G91 words, arcs, canned
//     cycles, cutter compensation) are "cannot verify" unless the interpreter's start point,
//     mapped through the current offset and H, equals the machine position (1e-6 mm). This
//     closes the first move after M06 / G28 / an offset change.
//   - Unknown start position: a motion from an axis position that is unknown is simulated
//     only if every unknown axis is linear and horizontal and every moving-vs-static body set
//     stays vertically separated by more than the near-miss clearance over the whole motion
//     (then no X/Y path can make contact); otherwise "cannot verify".
//
// Motion paths
//   - Linear feed: one straight segment in joint space. On this machine every link only
//     translates, so the translation-only sweep of RFC 0008 is exact.
//   - Rapid and G28: the straight segment AND the dog-leg path (every axis at its own
//     rapid_rate, all starting together) are both swept, because the control's rapid path is
//     not confirmed. Rapid rates of 0 leave only the straight path (stated in assumptions).
//   - Arcs: chords with deviation <= maxChordDeviation (curvature bound R * phi^2 / 8, valid
//     for helices), plus the start/end radius mismatch; that total is added to every clearance
//     on the arc, so chords never hide a contact.
//
// Contacts (per motion, per moving body and world, the first contact along the motion)
//   flutes vs stock while feeding ................ cutting, not an issue
//   flutes vs stock on a rapid / G28 ............. kRapidIntoStock
//   shank / holder vs stock ...................... kShankContact / kHolderContact
//   spindle-link machine body vs stock ........... kSpindleContact
//   anything vs a fixture ........................ kFixtureContact
//   tool / spindle bodies vs other machine bodies, kMachineContact
//     and workpiece-side bodies vs machine bodies
//   distance in (0, nearMissClearance] ........... kNearMiss (warning); not for flutes vs stock
//   axis past travel ............................. kAxisOverTravel (axis, value, limit)
//   joint feed above max_feed .................... kFeedOverLimit (warning)
//   feed move with the spindle off ............... kSpindleOffFeed
// Each issue carries program, line, motion index, body names, axis positions at the contact,
// the work offset and the H register and value in use, and the stock snapshot.
//
// Stock contacts. The stock is V2's height map (HeightMapStock), cut motion by motion by this
// simulation, exported as a closed mesh (heightmap_mesh.h) into the CollisionWorld at each tool
// change and whenever stockRefreshVolume mm^3 were removed since the last export. Between
// exports the mesh holds at least as much material as the current stock (removal only takes
// material away), so it never misses a contact. A stock contact or near miss found on a
// mesh older than the current stock is confirmed before it is reported: for flutes on a rapid
// by V2's own isClear() on the current snapshot, for the other bodies by exporting the current
// snapshot and checking the motion again. A shank, holder, or spindle contact with the stock
// on a feed is then checked once more against the motion's own cut (the flutes cut ahead of
// the bodies that trail them, as in a plunge): the motion is split into pieces of at most
// min(5, half the height of the lowest non-flute tool part above the tip) mm, and piece k is
// swept against the stock after pieces 0..k-1; a body trailing the flutes never reaches what
// the current piece removes, so this cannot hide a contact. Each issue says which snapshot
// decided it. Near misses are not reported for the shank against the stock (it rides in its
// own cut).
//   - "G91 G28 Z0." before the first M06 (no known tool) is accepted as a straight retract to
//     machine Z home, with a stated assumption; other motions without a known tool cannot be
//     verified.
// The height map records material at cell centres; to compare bodies with it consistently the
// tool bodies used against stock are shrunk radially by resolution * sqrt(2) / 2 +
// stockContactTolerance and raised by stockContactTolerance (tool_bodies.h erodeProfile): a
// contact reported against the mesh then is a contact in V2's own terms. Stock contacts
// shallower than that tolerance are left to V2's checks, which run on every removal as an
// independent second check (holder as V2's conservative cylinder) and are reported as
// kHeightMap* issues.
//
// Determinism: issues are sorted by motion index (execution order), then line, kind, and body
// names. No unordered containers, no clocks, single-threaded. The CollisionWorld factory is
// injected; the FCL adapter (engine/adapters/fcl) and the test fake both work.
#pragma once

#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include "engine/ports/collision_world.h"
#include "engine/sim/interp/gcode_interpreter.h"
#include "engine/sim/setup/hsim_setup.h"
#include "engine/sim/setup/prerun_check.h"
#include "engine/types/result.h"
#include "engine/types/tool.h"
#include "engine/types/vec.h"

namespace cam::sim::machine {

using CollisionWorldFactory = std::function<std::unique_ptr<CollisionWorld>()>;

// Where X and Y go at M06. The machine file's tool_change_position gives all three axes, but
// many Haas mills move only Z for a tool change; until the shop confirms, the default treats
// X/Y as unknown after M06 (see "Unknown start position").
enum class ToolChangeXY { kUnknown, kStay, kMoveToToolChangePosition };

struct SimOptions {
  double nearMissClearance = 2.0;        // mm
  double maxChordDeviation = 0.01;       // mm, arcs
  double stockResolution = 0.25;         // mm, height-map cell
  double stockContactTolerance = 0.01;   // mm, see "Stock contacts"
  double stockRefreshVolume = 2000.0;    // mm^3 removed before the stock mesh is re-exported
  int stockCommitMotions = 1000;         // motions cut into the height map per batch
  int maxStockSnapshots = 16;            // height-map snapshots kept before compacting
  ToolChangeXY toolChangeXY = ToolChangeXY::kUnknown;
  std::optional<Vec3> initialPosition;   // machine X/Y/Z at program start, if known
};

enum class RunStatus { kVerified, kIssuesFound, kCannotVerify };

enum class Severity { kError, kWarning, kCannotVerify };

enum class IssueKind {
  kCannotVerify,
  kAxisOverTravel,
  kFeedOverLimit,
  kSpindleOffFeed,
  kRapidIntoStock,
  kShankContact,
  kHolderContact,
  kSpindleContact,
  kFixtureContact,
  kMachineContact,
  kNearMiss,
  kHeightMapRapidIntoStock,   // V2 second check
  kHeightMapHolderContact,    // V2 second check (conservative holder cylinder)
  kHeightMapShankContact,     // V2 second check
  kToolLengthMismatch,        // G43 H: H - S differs from the spindle tool's gauge length
};

enum class BodyRole { kFlutes, kShank, kHolder, kSpindleBody, kMachineBody, kFixture, kStock };

struct AxisPosition {
  std::string address;
  double value = 0.0;          // mm; NaN if unknown
};

struct Issue {
  IssueKind kind = IssueKind::kCannotVerify;
  Severity severity = Severity::kCannotVerify;
  std::string program;
  int line = 0;
  long long motionIndex = -1;  // index into the interpreted motions; -1 for setup issues
  std::vector<std::string> bodies;  // contacts: moving body first
  std::vector<BodyRole> roles;
  double distance = 0.0;       // contacts and near misses, mm
  std::vector<AxisPosition> axes;   // machine axis positions at the event
  std::string axis;            // over-travel / feed: address
  double value = 0.0, limit = 0.0;
  int tool = 0;
  std::string workOffset;      // e.g. "G54"
  Vec3 workOffsetValue;
  int lengthOffset = -1;       // H register in use (-1: G49 / none)
  double lengthOffsetValue = 0.0;
  std::string stockSnapshot;   // stock state that decided a stock contact
  std::string message;
};

struct StockSnapshotInfo {
  int index = 0;               // 0 = initial box
  long long throughMotion = -1;  // last motion cut into it (-1: none)
  std::string reason;          // "initial", "tool change", "volume", "confirm"
  double volume = 0.0;         // material, mm^3
};

struct MachineSimResult {
  RunStatus status = RunStatus::kCannotVerify;
  std::vector<Issue> issues;
  std::vector<std::string> assumptions;   // what the result depends on, for the machinist
  std::size_t interpretedMotions = 0;
  std::size_t simulatedMotions = 0;
  std::size_t toolChangeMoves = 0;        // M06 retracts simulated (not interpreted motions)
  std::vector<StockSnapshotInfo> stockSnapshots;   // meshes exported, in order
};

// Inputs of one run. `assemblies` from setup::buildSimulationInputs(); `programTexts` maps the
// names used in Motion::program (InterpOptions::mainProgramName and "O<n>") to their texts.
struct MachineSimInput {
  const setup::Setup* setup = nullptr;
  const std::map<int, ToolAssembly>* assemblies = nullptr;
  const InterpResult* interp = nullptr;
  const InterpOptions* interpOptions = nullptr;   // the options the program was interpreted with
  std::string_view mainText;
};

Result<MachineSimResult> simulateOnMachine(const MachineSimInput& input, const CollisionWorldFactory& factory,
                                           const SimOptions& options = {});

// Whole pipeline for one program: prerunCheck (V7), buildSimulationInputs, interpret (V1/V6),
// simulateOnMachine. Setup problems and interpreter errors become issues (interpreter errors:
// kCannotVerify with the interpreter's line), so the result is always a report.
Result<MachineSimResult> runProgramOnMachine(const setup::Setup& setup, std::string_view mainText,
                                             const std::string& mainName,
                                             const std::map<int, std::string>& subprogramTexts,
                                             const CollisionWorldFactory& factory, const SimOptions& options = {});

const char* issueKindName(IssueKind kind);   // e.g. "fixture_contact"
const char* severityName(Severity severity);
const char* runStatusName(RunStatus status);
const char* bodyRoleName(BodyRole role);

}  // namespace cam::sim::machine
