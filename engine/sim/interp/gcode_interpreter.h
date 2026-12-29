// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
//
// Package V1 / V6: interpreter for Fanuc-style G-code. Turns an NC program into explicit motions
// (canned cycles expanded, subprograms inlined, cutter compensation applied) so simulation checks
// the code as the control reads it, not CLData.
//
// The dialect is data (RFC 0011, card C3): InterpOptions::dialect, a compiled controller profile
// (engine/sim/controller/dialect.h), says which G and M codes exist and which catalogue behaviour
// each one has, the modal groups, the letters a block may hold, the comment, block-delete and
// decimal-point rules, the serial output keyword and the power-up modes. The interpreter dispatches
// on the behaviour, never on the code number: a code the profile does not list is refused, a code
// listed as "refuse" is refused with the profile's reason, a code listed as "unset" is cannot verify,
// and a profile whose power-up modes or lexical rules are unset refuses every program at its first
// block. Without a dialect the interpreter uses the Haas classic profile
// (controllers/haas_classic.controller.json, embedded at build time), the meaning hsim.machine/3
// files have; that fallback is transitional until the setup readers pass the dialect (RFC 0011
// steps 4-5). The code lists below are that profile's.
//
// Fail closed (decision 0009 rule 1): anything not modelled exactly is an error carrying the
// program and source line ("line 12: ..." for the main program, "O1000 line 3: ..." for a
// subprogram, with the call chain appended). Never a silent pass.
//
// Coordinates are reported in the active work coordinate system (program frame), mm.
// Components the program has not established yet (before the first move on an axis, or after a
// G28 return when InterpOptions does not give what places machine home: homeWorkOffsets,
// homeG52AtStart, g28LengthOffset) are NaN.
//
// Supported G codes: G0 G1 G2 G3 G4 G10 G12 G13 G17 G18 G19 G20 G21 G28 G40 G41 G42 G43 G49 G52
// G53 G54-G59 G70 G71 G72 G73 G74 G76 G77 G80 G81 G82 G83 G84 G85 G86 G89 G90 G91 G92 G94 G98
// G99 G103 G110-G129 G154 G187. M codes: M0 M1 M2 M3 M4 M5 M6 M8 M9 M19 M30 M88 M89 M97 M98 M99.
// Words: N O T S F H D L X Y Z I J K R Q P, and A B C only for the rotary axes named in
// InterpOptions::rotaryAxes (joint positions on G0/G1; see RotaryAxisOptions). Several of these are behind InterpOptions values that
// default to "unset" or false (refused until the machine profile / caller sets them): G10, G52 and
// G92 (allowOffsetChanges, plus coordinateSystem for G52/G92), G53 (allowMachineCoordinateMoves),
// G12/G13 (circularPocketPath), G72 (boltLineFirstHole), G76/G77 (boringShift).
// Arcs: IJK (incremental from the start point) or R. Anything else is an error with a line number.
// Every word in a block must be read by some code in that block: an I, J, K, R, Q, P, L or H word
// that nothing uses is an error ("has no meaning in this block"), never silently dropped.
// Refused (cannot verify): G51/G50 scaling, G68/G69 rotation, G60, G87 (manual retract), G44,
// G47 engraving, G65 macro calls (probing, tool measuring), macros (#, [ ]: #3006 messages,
// parametric feeds), M codes not listed; a length word (X Y Z I J K R Q) without a decimal point
// and not zero (the control reads it in the least increment, X1 = 0.0001 in); two different
// codes of one modal group in a block (G80 G00 / G80 G01 excepted); a canned-cycle hole started
// with the tool below R (G77 excepted).
// DPRNT[text] (Haas macro serial output) with literal text only is accepted as a note: it sends
// text out of the RS-232 port and moves nothing (findDprnt below); DPRNT with '#' is refused. See haas_dialect_test.cc for the behaviour of each code and the
// assumptions (marked ASSUMPTION in gcode_interpreter.cc) for the machinist to confirm.
//
// Subprograms: M97 P<n> [L<k>] calls the block labelled N<n> in the program that is running;
// M98 P<n> [L<k>] calls program O<n> from InterpOptions::subprograms; M99 returns (and repeats the
// call while L is not used up). M97 and M98 calls share one nesting limit
// (InterpOptions::maxSubprogramNesting). M99 in the main program (on the control: jump back to the
// start, an endless loop) and M99 P are errors. A subprogram that ends without M99 is an error.
//
// Cutter compensation G41/G42 (G17 only) with D registers from InterpOptions::dOffsets, computed
// as in cutter_comp.h. Motion.from/to are the compensated tool-centre path; Motion.programmedTo is
// the programmed end point of the block. Start-up and cancel must be G0/G1 XY moves. While comp is
// active these are errors: plane, unit or work offset change, tool change, canned cycles, G28,
// G41/G42 again, a different D, program end. G18/G19 comp is "cannot verify".
//
// Errors: the Error message keeps the "line N: ..." form; interpret() with an InterpFailure* also
// reports a stable RefusalKind so callers need not match message text.
//
// Controller-specific behavior is explicit in InterpOptions (peck clearance, chip-break retract,
// D-register measure, comp start-up type, nesting limit). Values that decide where the tool goes
// and have no safe default are "unset" and make the program an error until the machine profile
// sets them. Fixed, not an option: Setting 28 ON (a canned-cycle block without X/Y drills at the
// current position), the value on the shop's control (docs/hsim/shop-haas-settings.md).
#pragma once

#include <cstddef>
#include <limits>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include "engine/types/result.h"
#include "engine/types/toolpath.h"
#include "engine/types/vec.h"

namespace cam::sim {

namespace controller {
struct Dialect;  // engine/sim/controller/dialect.h
}

// How D-register values are measured (Haas Setting 40). kUnset: G41/G42 is an error.
enum class DOffsetMeasure { kUnset, kRadius, kDiameter };

// How the tool enters and leaves cutter compensation (see cutter_comp.h), Haas Setting 43. The
// geometry is Fanuc-style compensation (Haas Setting 58 = FANUC); a caller whose control uses another
// style passes kUnset. kUnset: G41/G42 is an error. Type A: perpendicular to the first / last contour element. Type B: the start-up / cancel
// line is offset too and joined to the contour at the corner.
enum class CompStartup { kUnset, kTypeA, kTypeB };

// Haas Setting 27: direction G76/G77 shift the boring bar away from the wall. kUnset: G76/G77 are
// errors.
enum class BoringShift { kUnset, kXPlus, kXMinus, kYPlus, kYMinus };

// Haas Setting 33: coordinate system style, which decides what G52 and G92 do. Only kHaas is
// modelled (the shop's setting); kUnset, kFanuc and kYasnac make G52/G92 errors.
enum class CoordinateSystemStyle { kUnset, kHaas, kFanuc, kYasnac };

// How G04 P (and a canned-cycle dwell P) is read. kUnset: the dwell is recorded with its raw P and
// unknown seconds (it does not move the tool, so the path is unaffected).
//   kSeconds: P is seconds with or without a decimal point.
//   kDecimalSecondsIntegerMilliseconds: P1.5 = 1.5 s, P1500 (no decimal point) = 1.5 s.
enum class DwellPUnits { kUnset, kSeconds, kDecimalSecondsIntegerMilliseconds };

// Position of the Optional Stop switch for M01. Never changes the path; recorded on the event.
enum class OptionalStopSwitch { kUnset, kOn, kOff };

// G12/G13 circular pocket tool path. The operator's manual describes the words but not the exact
// lead-in, so the path is an assumption the machinist must confirm against the control's graphics.
//   kUnset: G12/G13 are errors.
//   kAssumedSemicircleLeadIn: from the centre, a half-circle lead-in (diameter = path radius) to
//     the point at +X, a full circle, a half-circle lead-out back to the centre (see the .cc).
// Machine file key circular_pocket_path ("unset" / "semicircle_lead_in"). Only the I-only form is
// modelled (one finish circle, or G91 Z steps with L); K/Q multi-pass stays refused because the
// step between circles is not documented.
enum class CircularPocketPath { kUnset, kAssumedSemicircleLeadIn };

// Whether G28 cancels tool length compensation (G43). The 2005 Haas workbook says only that G28
// ignores the tool length offset [WB p.47]; later Haas manuals list G28 among the codes that
// cancel it. Which one the shop's control does decides where Z goes on the next Z move.
//   kUnset: after a G28 with G43 active, the tool length state is not known: a block that moves Z
//     (a Z word, a canned cycle, G12/G13, a pattern) is refused until a G43 or G49 block sets it
//     again, and the program Z of machine home after G28 Z is not known.
//   kCancels: G28 cancels G43 (as G49) after its own moves.
//   kKeeps: G43 and its H stay active.
enum class G28LengthOffset { kUnset, kCancels, kKeeps };

// G72 (bolt holes along a line): where the first hole is. kUnset: G72 is an error.
enum class BoltLineFirstHole { kUnset, kAtStartPoint, kOneSpacingFromStart };

// ---- Rotary axes (V5 milestone M1, RFC 0010 sections 1, 2.3, 4 and 5) ----
// A/B/C words are joint positions in joint mode on G0/G1: degrees in the program, radians in
// Motion. Everything the control decides is an option below with a fail-closed default. With
// InterpOptions::rotaryAxes empty (a 3-axis machine) A, B and C stay "unsupported word" exactly as
// before and every Motion's rotary maps are empty.
// These enums are the one definition shared with the machine simulator (engine/sim/machine,
// SimOptions::rotaryAxes and rapidPath use them directly; no conversion between packages).

// How a feed move (G1) interpolates this joint without TCPC (machine file
// rotary.<addr>.interpolation). kUnset: a G1 that turns this axis is "cannot verify".
//   kJointLinear: all joints move together along a straight joint-space line (RFC 0010 2.3).
enum class RotaryInterpolation { kUnset, kJointLinear };

// How an absolute (G90) word moves this joint (machine file rotary.<addr>.wrap). kUnset: every
// word on this axis is "cannot verify".
//   kNotContinuous: a limited axis; the word is the joint position in degrees (G91: added to it).
//   kUnwound: a continuous axis read like a linear one: the word is the multi-turn joint position
//     (G91: added to it).
//   kShortestPath: a continuous axis; the word is the target angle in [0, 360) and the control
//     turns the shorter way. A target exactly 180 deg away, a word outside [0, 360) and G91 words
//     are "cannot verify".
//   kSignedDirection: a continuous axis; |word| in [0, 360) is the target angle and the sign is
//     the direction of turn (C-0. turns negative to 0). A word whose target is the current angle
//     (no turn or a full turn?) and G91 words are "cannot verify".
enum class RotaryWrap { kUnset, kNotContinuous, kUnwound, kShortestPath, kSignedDirection };

// Path of a rapid that moves a rotary axis together with any other axis (machine file
// rapid_path). The interpreter only refuses with kUnset; the machine simulator builds the path.
//   kUnset: such a rapid is "cannot verify" (a rapid that turns one rotary axis alone is fine).
//   kSynchronized: a straight joint-space line.  kIndependentAxes: each axis at its own rate.
enum class RapidPath { kUnset, kSynchronized, kIndependentAxes };

// How F is read on a G94 feed move that turns a rotary axis (machine file
// controller_profile.rotary_feed_g94). It changes feed checks and cycle time, never the path.
// kUnset: a G1 that turns a rotary axis is "cannot verify". Motion::feed stays F in mm/min as
// written; with kCombinedDegMm degrees count as mm in it.
enum class RotaryFeedG94 { kUnset, kCombinedDegMm, kToolTip };

struct RotaryAxisOptions {
  RotaryInterpolation interpolation = RotaryInterpolation::kUnset;
  RotaryWrap wrap = RotaryWrap::kUnset;
};

struct InterpOptions {
  // The control's G-code dialect (see the top of this file). nullptr: the Haas classic profile, as
  // hsim.machine/3 files mean (transitional, RFC 0011 steps 4-5). Only the dialect's literal
  // parameters are read; a parameter that refers to a machine setting is not, because the setting
  // values below are still these options (RFC 0011 step 4, card C4). Its power-up units are this
  // struct's controlInInch.
  std::shared_ptr<const controller::Dialect> dialect = nullptr;

  double peckClearance = 1.0;      // G83: rapid back down to this distance above the last depth
  double peckRetractAboveR = 0.0;    // G83: each chip-clearing retract goes this far above R (Haas Setting 52)
  double chipBreakRetract = 0.5;     // G73: retract after each peck
  double arcRadiusTolerance = 0.002; // |start-center| vs |end-center| mismatch allowed, mm
  bool blockDelete = true;           // skip lines starting with '/'
  // Units the control is set to (Haas Setting 9). Every option value here is in mm whatever the
  // control's units: the caller converts offsets and settings read off an inch control.
  //   controlInInch = false (mm control): the program starts in mm. G20 is "cannot verify" (an
  //     error with the line) unless allowInchPrograms, because the control would read its offsets
  //     and settings in different units than the program; allowInchPrograms is for callers whose
  //     offsets and settings are already in the program's units.
  //   controlInInch = true (inch control): the program starts in inch and G20 is accepted. G21 is
  //     "cannot verify" for the same reason, mirrored.
  bool controlInInch = false;
  bool allowInchPrograms = false;

  // Subprograms for M98 P<n>: program number -> program text (as stored on the control).
  std::map<int, std::string> subprograms;
  int maxSubprogramNesting = 4;      // M97 + M98 levels below the main program
  long long maxBlocks = 5'000'000;   // executed-block limit (guards against runaway L counts)
  std::string mainProgramName;       // names the main program in Motion.program and errors

  // Cutter compensation.
  std::map<int, double> dOffsets;    // D register -> value in mm (geometry + wear, as the control sums)
  DOffsetMeasure dOffsetMeasure = DOffsetMeasure::kUnset;
  CompStartup compStartup = CompStartup::kUnset;
  int compMaxNonPlaneBlocks = 1;     // blocks without XY motion (Z-only, or none: M08, G04) allowed
                                     // between two XY moves in comp

  // Haas settings and caller switches added for V6 (all fail closed by default).
  BoringShift boringShift = BoringShift::kUnset;                   // Setting 27
  CoordinateSystemStyle coordinateSystem = CoordinateSystemStyle::kUnset;  // Setting 33
  DwellPUnits dwellPUnits = DwellPUnits::kUnset;
  OptionalStopSwitch optionalStop = OptionalStopSwitch::kUnset;
  CircularPocketPath circularPocketPath = CircularPocketPath::kUnset;
  BoltLineFirstHole boltLineFirstHole = BoltLineFirstHole::kUnset;
  // G10, G52 and G92 change offsets mid-program. The interpreter records each change
  // (InterpResult::offsetChanges, Motion::offsetChanges, Motion::localShift), but the machine
  // simulator does not apply them yet, so they are refused unless the caller says it does.
  bool allowOffsetChanges = false;
  // G154 P1-P99 selects the extra work offsets only from Haas software 12.02; before that G154
  // was a five-axis tapping cycle. False (version unknown): G154 is an error. G110-G129 (the same
  // offsets as G154 P1-P20) are accepted either way.
  bool g154SelectsWorkOffset = false;
  // G53 moves are reported in machine coordinates (Motion::machineCoords / machineTo); refused
  // unless the caller places them.
  bool allowMachineCoordinateMoves = false;
  // G53 Z while G43 is active ("G90 G53 G0 Z0." as the Fusion 360 Haas posts retract). The 2005
  // workbook only says to cancel the offset with G49 in the G53 block [WB p.48].
  //   false (not known): refused.
  //   true: the control ignores the tool length offset for the G53 move itself (Motion::machineTo
  //     is the gauge line's machine Z, as the machine simulator places it). G43 stays modal, but
  //     whether H applies again on the next program Z move is not documented, so a block that
  //     moves Z in program coordinates (a Z word, a canned cycle, G12/G13, a pattern, G28) is
  //     refused until a G43 H or G49 block sets the tool length state again.
  bool g53IgnoresLengthOffset = false;

  // Machine home after G28. G28 sends the named axes (every axis without axis words) to machine
  // zero: machine coordinate 0 on that axis (the machine file's convention, as the machine
  // simulator uses). To know the program position there (so G91 words after G28 can be placed),
  // the interpreter needs what maps program to machine coordinates:
  //   program = 0 - (work offset + homeG52AtStart + G52/G92 shift) [- H on Z with G43 active]
  // homeWorkOffsets: work offset code ("G54", "G154 P7") -> machine coordinates, mm, as the
  // program starts (G10 L2/L20 changes the program makes are applied on top). homeG52AtStart: the
  // G52 shift on the control at program start. homeLengthOffsets: H register -> mm (geometry +
  // wear), used only with g28LengthOffset kKeeps. A value that is missing (offset not given, no
  // G52 at start, H not given or changed by G10) leaves that axis unknown after G28, as before.
  std::map<std::string, Vec3> homeWorkOffsets;
  std::optional<Vec3> homeG52AtStart;
  std::map<int, double> homeLengthOffsets;
  G28LengthOffset g28LengthOffset = G28LengthOffset::kUnset;

  // Rotary axes the machine has, by program address ("A", "B" or "C"; any other key is an error).
  // Empty: a 3-axis machine. See RotaryAxisOptions, RapidPath, RotaryFeedG94 above.
  std::map<std::string, RotaryAxisOptions> rotaryAxes;
  // Joint values of the rotary axes as the program starts (radians, as the machine stands when the
  // program is run: the machine simulator's SimOptions::initialRotary). An address that is missing
  // starts unknown (NaN in Motion::rotaryFrom until the first absolute word on it). Keys must be
  // rotaryAxes keys and values finite, else the run is refused.
  std::map<std::string, double> rotaryStart;
  RapidPath rapidPath = RapidPath::kUnset;
  RotaryFeedG94 rotaryFeedG94 = RotaryFeedG94::kUnset;
};

enum class MotionKind { kRapid, kLinear, kArc, kHome };

struct Motion {
  MotionKind kind = MotionKind::kRapid;
  Vec3 from;
  Vec3 to;
  Vec3 center;                       // arcs only
  Plane plane = Plane::kXY;          // arcs only
  bool ccw = false;                  // arcs only
  double feed = 0.0;                 // mm/min; 0 for rapids and returns
  int line = 0;                      // 1-based line in the file named by `program`
  std::string program;               // source: mainProgramName for the main file, "O<n>" for M98
  int tool = 0;                      // active tool number
  double spindleRpm = 0.0;
  bool spindleOn = false;            // M codes act after the block's motion (Haas), so "S.. M03" on a
                                     // move block starts the spindle after that move
  bool fromCycle = false;            // generated by canned-cycle / pattern / pocket expansion
  std::string wcs = "G54";           // "G54".."G59" or "G154 P1".."G154 P99" (G110-G129 = G154 P1-P20)
  bool cutterComp = false;           // from/to are the compensated tool-centre path
  Vec3 programmedTo;                 // end point of the block as programmed (before comp)

  // Modal state at the source block (V6), so consumers need not re-read the program text.
  bool lengthComp = false;           // G43 active
  int hRegister = -1;                // H of the last G43 block; -1 none
  int dRegister = -1;                // last D word; -1 none
  bool incremental = false;          // G91 active
  // The source block has M06. Always false today: M06 in a block with motion is refused, so a tool
  // change is reported as InterpEvent kToolChange between motions.
  bool toolChangeBlock = false;
  int requestedTool = 0;             // last T word (may differ from `tool` before M06)
  int spindleDirection = 0;          // +1 M03, -1 M04, 0 stopped (M05, M19, or a cycle's oriented stop)
  // The spindle is stopped at its oriented position: after M19, and on the G76/G77 moves made
  // with the oriented stop (shift, retract or rapid in, shift back). False while it turns, and
  // after M05, M06, M00 and a stopping M01 (angle not known), and on G86's spindle-stopped retract.
  bool spindleOriented = false;
  bool floodCoolant = false;         // M08 on / M09 off
  bool throughSpindleCoolant = false;  // M88 on / M89 off
  bool g28Block = false;             // the source block is a G28
  bool g53Block = false;             // the source block is a G53
  int cycleCode = 0;                 // G code of the cycle / pattern that generated it (81, 12, ...); 0 none
  int patternCode = 0;               // 70, 71, 72 when generated by a bolt-hole pattern; 0 none
  // Machine-coordinate move (G53). `to` is NaN on the commanded axes (the program-frame position is
  // unknown to the interpreter); machineTo holds the commanded machine coordinate (mm, tool length
  // offset not applied) on those axes and NaN on the others.
  bool machineCoords = false;
  Vec3 machineTo{std::numeric_limits<double>::quiet_NaN(), std::numeric_limits<double>::quiet_NaN(),
                 std::numeric_limits<double>::quiet_NaN()};
  // G52 + G92 shift (mm) added to the work offset: machine = work offset + localShift + position.
  Vec3 localShift;
  // Number of InterpResult::offsetChanges applied before this motion.
  std::size_t offsetChanges = 0;
  // Axis words written in the source block (X, Y, Z in any role: absolute or G91 value, G53
  // machine value, G28 intermediate point, canned-cycle hole position or depth). Every motion a
  // block generates carries the same flags, so consumers need not re-read the line.
  bool xWord = false;
  bool yWord = false;
  bool zWord = false;

  // Rotary joints (V5 M1), keyed by program address as KinematicModel's JointValues ("A", "B",
  // "C"): radians, joint values (not wrapped). One entry per InterpOptions::rotaryAxes key on every
  // motion; both maps are empty on a 3-axis machine. NaN: not established yet (before the first
  // absolute word on that axis). The joint path of the motion runs from rotaryFrom to rotaryTo
  // (for kShortestPath / kSignedDirection the value is unwrapped, so 350 -> 10 deg on a +20 deg
  // turn is reported as 350 -> 370 deg). Only G0/G1 blocks change them; every other motion has
  // rotaryFrom == rotaryTo. rotaryWords: the addresses written in the source block, e.g. "BC".
  std::map<std::string, double> rotaryFrom;
  std::map<std::string, double> rotaryTo;
  std::string rotaryWords;
};

// Offset changes made by the program (G10, G52, G92), in order.
enum class OffsetChangeKind { kWorkOffset, kToolLength, kToolLengthWear, kDiameter, kDiameterWear, kLocalShift, kG92Shift };

struct OffsetChange {
  OffsetChangeKind kind = OffsetChangeKind::kWorkOffset;
  std::string program;
  int line = 0;
  std::string target;                // "G54".."G59", "G154 P7", "H5", "D3", "G52", "G92"
  bool incremental = false;          // G10 in G91: values add to the register
  Vec3 xyz{std::numeric_limits<double>::quiet_NaN(), std::numeric_limits<double>::quiet_NaN(),
           std::numeric_limits<double>::quiet_NaN()};  // mm; NaN = axis not given. G52/G92: the shift now in force
  double value = std::numeric_limits<double>::quiet_NaN();  // H/D registers, mm
  std::size_t motionIndex = 0;       // motions emitted before the change
};

// Non-motion events, in program order, so consumers need not re-read the program text.
//   kToolLengthOffset: a block with G43 or G49 that generated no motion (lengthComp and hRegister
//     give the state after it). A G43/G49 in a block with motion is seen on that block's motions.
//   kSpindleReverse: the spindle reverses while running: M03 <-> M04, or inside a tapping cycle
//     (G84/G74: at the hole bottom, and back at R; also at the cycle start when the spindle ran
//     the other way). spindleDirection is the new direction, cycleCode 84/74 inside a cycle.
//   kDwell also covers the hole-bottom dwell of G82/G89 (and G73/G76/G83 with P), with cycleCode.
enum class EventKind {
  kToolChange,
  kProgramStop,
  kOptionalStop,
  kSpindleOrient,
  kDwell,
  kCoolant,
  kNote,
  kToolLengthOffset,
  kSpindleReverse,
};

struct InterpEvent {
  EventKind kind = EventKind::kNote;
  std::string program;
  int line = 0;
  std::size_t motionIndex = 0;       // motions emitted before the event
  int tool = 0;                      // kToolChange: the tool loaded
  double dwellP = std::numeric_limits<double>::quiet_NaN();        // kDwell: P as written
  bool dwellPHasDecimal = false;
  double dwellSeconds = std::numeric_limits<double>::quiet_NaN();  // NaN unless InterpOptions::dwellPUnits is set
  bool stops = true;                 // kOptionalStop: false when the switch is off; true when on or unknown
  bool switchKnown = true;           // kOptionalStop: false when InterpOptions::optionalStop is unset
  std::string text;                  // kCoolant: "M08", ...; kNote: what was accepted without modelling
  bool lengthComp = false;           // kToolLengthOffset: G43 active after the block
  int hRegister = -1;                // kToolLengthOffset: H in use after the block (-1: G49)
  int spindleDirection = 0;          // kSpindleReverse: +1 M03 direction, -1 M04 direction
  int cycleCode = 0;                 // kDwell / kSpindleReverse from a canned cycle: its G code; 0 none
};

struct InterpResult {
  std::vector<Motion> motions;
  std::vector<std::string> warnings;
  std::string programNumber;
  bool reachedEnd = false;           // M30 / M2 seen
  std::vector<OffsetChange> offsetChanges;
  std::vector<InterpEvent> events;
};

// Stable classification of an interpreter error (the message text is for people).
enum class RefusalKind {
  kNone,
  kSyntax,               // malformed block: unbalanced comment, bad number, word twice
  kUnsupportedWord,      // a letter the interpreter does not read (A, B, E, #, ...)
  kUnsupportedCode,      // a G or M code that is not modelled
  kNeedsMachineSetting,  // modelled, but an InterpOptions value it needs is unset
  kNotEnabled,           // modelled and recorded, but the caller has not enabled it (offset changes, G53)
  kCannotVerify,         // a form or combination of codes that is not modelled
  kUnusedWord,           // a word nothing in the block reads
  kControlAlarm,         // the control would alarm (missing feed, R below Z, ...)
  kUnknownPosition,      // a move that needs a position the program has not established
  kUnitsMismatch,        // G20 on an mm control / G21 on an inch control
  kArcPlaneWords,        // a centre word along the plane normal
  kArcGeometry,          // arc radius mismatch, R too small, ...
  kCutterComp,           // cutter compensation alarm or unmodelled case
  kSubprogramNotFound,   // M98 program not supplied, M97 label missing
  kSubprogramFlow,       // M99 in main, nesting too deep, no M99, header mismatch
  kRunawayProgram,       // executed-block limit
  kToolLengthNoH,        // G43 without an H word
  kCutterCompInterference,  // cutter compensation interference alarm (offset path reverses, no inside corner,
                            // inside arc not larger than the comp radius)
};
const char* refusalKindName(RefusalKind kind);

struct InterpFailure {
  RefusalKind kind = RefusalKind::kNone;
  std::string message;               // same text as the returned Error's message
};

// Haas macro output statement "DPRNT[text]": sends text out of the RS-232 port (Haas does not
// need POPEN/PCLOS). It moves no axis and changes no modal state. `block` is one block's text with
// comments, ';' remarks and the block-delete slash already removed. nullopt: no "DPRNT" in the
// block. Otherwise `start` is where "DPRNT" begins (the caller reads the words before it) and
// `plainText` says whether it is the modelled form: "DPRNT", '[', text without '#', '[' or ']',
// then ']' ending the block. The interpreter and the scanners treat a plain DPRNT as no block
// words; every other form is refused (macro variables).
struct DprntStatement {
  std::size_t start = 0;
  bool plainText = false;
  std::string text;                  // between the brackets (plainText only)
};
std::optional<DprntStatement> findDprnt(std::string_view block);

Result<InterpResult> interpret(std::string_view program, const InterpOptions& options = {});
// Same, and on error fills *failure (when not null) with the refusal kind.
Result<InterpResult> interpret(std::string_view program, const InterpOptions& options, InterpFailure* failure);

}  // namespace cam::sim
