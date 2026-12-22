// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
//
// Package V1 / V6: interpreter for Haas (Fanuc-style) G-code. Turns an NC program into explicit
// motions (canned cycles expanded, subprograms inlined, cutter compensation applied) so simulation
// checks the code as the control reads it, not CLData.
//
// Fail closed (decision 0009 rule 1): anything not modelled exactly is an error carrying the
// program and source line ("line 12: ..." for the main program, "O1000 line 3: ..." for a
// subprogram, with the call chain appended). Never a silent pass.
//
// Coordinates are reported in the active work coordinate system (program frame), mm.
// Components the program has not established yet (before the first move on an axis, or after a
// G28 return) are NaN.
//
// Supported: G0 G1 G2 G3 G4 G17 G18 G19 G20 G21 G28 G40 G41 G42 G43 G49 G54-G59 G73 G80 G81 G82
// G83 G84 G85 G90 G91 G94 G98 G99; M0 M1 M2 M3 M4 M5 M6 M8 M9 M30 M97 M98 M99;
// words N O T S F H D L X Y Z I J K R Q P.
// Arcs: IJK (incremental from the start point) or R. Anything else is an error with a line number.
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
// Controller-specific behavior is explicit in InterpOptions (peck clearance, chip-break retract,
// D-register measure, comp start-up type, nesting limit). Values that decide where the tool goes
// and have no safe default are "unset" and make the program an error until the machine profile
// sets them.
#pragma once

#include <map>
#include <string>
#include <string_view>
#include <vector>

#include "engine/types/result.h"
#include "engine/types/toolpath.h"
#include "engine/types/vec.h"

namespace cam::sim {

// How D-register values are measured (Haas Setting 40). kUnset: G41/G42 is an error.
enum class DOffsetMeasure { kUnset, kRadius, kDiameter };

// How the tool enters and leaves cutter compensation (see cutter_comp.h), Haas Setting 43. The
// geometry is Fanuc-style compensation (Haas Setting 58 = FANUC); a caller whose control uses another
// style passes kUnset. kUnset: G41/G42 is an error. Type A: perpendicular to the first / last contour element. Type B: the start-up / cancel
// line is offset too and joined to the contour at the corner.
enum class CompStartup { kUnset, kTypeA, kTypeB };

struct InterpOptions {
  double peckClearance = 1.0;        // G83: rapid back down to this distance above the last depth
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
  int compMaxNonPlaneBlocks = 1;     // Z-only blocks allowed between two XY moves in comp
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
  bool spindleOn = false;
  bool fromCycle = false;            // generated by canned-cycle expansion
  std::string wcs = "G54";
  bool cutterComp = false;           // from/to are the compensated tool-centre path
  Vec3 programmedTo;                 // end point of the block as programmed (before comp)
};

struct InterpResult {
  std::vector<Motion> motions;
  std::vector<std::string> warnings;
  std::string programNumber;
  bool reachedEnd = false;           // M30 / M2 seen
};

Result<InterpResult> interpret(std::string_view program, const InterpOptions& options = {});

}  // namespace cam::sim
