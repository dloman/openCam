// Height rules ported from FreeCAD CAM, https://github.com/FreeCAD/FreeCAD, at commit
// 9c2b215db1fd53729ce759051586c13718c8c50d: src/Mod/CAM/Path/Op/Base.py (updateDepths,
// checkDepths), src/Mod/CAM/PathScripts/PathUtils.py (depth_params),
// src/Mod/CAM/Path/Base/SetupSheet.py (default height offsets).
// Copyright 2014 Dan Falck, 2017 sliptonic, 2025 Billy Huddleston (FreeCAD project).
// LGPL-2.1-or-later.
//
// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
//
// Heights for an operation (reference/04, "Containment and heights"; task P1).
//
// Five heights, from highest to lowest, all Z in the setup frame (WCS), mm:
//   clearance  rapid height between operations and regions; assumed collision free.
//   retract    rapid height within the operation (FreeCAD "safe height").
//   feed       the rapid down to here ends; feed motion starts (above `top`).
//   top        top of material for this operation (FreeCAD "start depth").
//   bottom     final cutting depth (FreeCAD "final depth").
// Each is given as a reference plus an offset (HeightSpec) and resolved against the reference
// Z values of one setup (HeightReferences).
//
// Contract
//   * Pure functions of their arguments: no I/O, no global state, deterministic.
//   * Never throw. Invalid input returns ErrorCode::kInvalidArgument with a message naming
//     the height or parameter and the values involved.
//   * resolveHeights() only returns heights that satisfy
//       stockTop <= clearance, bottom <= top <= feed <= retract <= clearance
//     (each comparison with tolerance kHeightTolerance). Anything else is an error, so an
//     operation that got Heights back may rapid down to `feed` without further checks.
#pragma once

#include <optional>
#include <string>
#include <vector>

#include "engine/types/box.h"
#include "engine/types/frame.h"
#include "engine/types/params.h"
#include "engine/types/result.h"

namespace cam::ops {

// Two heights closer than this are equal for validation, mm. Absorbs rounding in offsets
// (10.1 + 0.2 != 10.3 in binary) without accepting any real inversion.
inline constexpr double kHeightTolerance = 1e-6;

// What a height is measured from.
enum class HeightRef {
  kWcs,              // absolute: Z in the setup frame (the WCS origin is Z = 0)
  kStockTop,
  kStockBottom,
  kModelTop,
  kModelBottom,
  kSelectionTop,     // highest point of the selected faces
  kSelectionBottom,  // bottom of the selected faces (see referencesFromBoxes)
};

// Parameter spelling of each reference: "wcs", "stock_top", "stock_bottom", "model_top",
// "model_bottom", "selection_top", "selection_bottom".
const char* toString(HeightRef ref);
std::optional<HeightRef> heightRefFromString(const std::string& s);

struct HeightSpec {
  HeightRef ref = HeightRef::kStockTop;
  double offset = 0.0;  // mm, added to the reference (positive is up)
};

struct HeightsSpec {
  HeightSpec clearance;
  HeightSpec retract;
  HeightSpec feed;
  HeightSpec top;
  HeightSpec bottom;
};

// Reference Z values for one setup, in the setup frame, mm.
struct HeightReferences {
  double stockTop = 0.0;
  double stockBottom = 0.0;
  double modelTop = 0.0;
  double modelBottom = 0.0;
  // Empty when no faces are selected; a height referencing the selection then fails.
  std::optional<double> selectionTop;
  std::optional<double> selectionBottom;
};

struct Heights {
  double clearance = 0.0;
  double retract = 0.0;
  double feed = 0.0;
  double top = 0.0;
  double bottom = 0.0;
  // Legal but unusual choices an operation should pass on as Diagnostic warnings:
  // retract below the stock top, bottom below the stock bottom.
  std::vector<std::string> warnings;
};

// Resolves and validates the five heights. See the contract above for the rules.
Result<Heights> resolveHeights(const HeightsSpec& spec, const HeightReferences& refs);

// The box `parentBox` (axis aligned in the frame's parent) as seen in `frame`: the bounds of
// its eight corners in frame coordinates. Exact when the frame axes are parallel to the
// parent's, conservative (never smaller) when the frame is rotated. Empty stays empty.
Box3 boxInFrame(const Box3& parentBox, const Frame& frame);

// Reference Z values from bounding boxes already expressed in the setup frame.
//   stockTop/Bottom, modelTop/Bottom: max.z / min.z of the stock and model boxes.
//   selectionTop: highest max.z of the selected faces.
//   selectionBottom: highest min.z of the selected faces. FreeCAD's rule (updateDepths): with
//     several faces the final depth is the shallowest of their bottoms, so no selected
//     feature is cut deeper than it goes. (FreeCAD's faceZmin() picks either the face's
//     min.z or the model's min.z, and both branches give the face's min.z for any face of
//     the model, so this is the face's min.z.)
// Errors: empty or non-finite stock or model box, empty face box.
Result<HeightReferences> referencesFromBoxes(const Box3& stockBox, const Box3& modelBox,
                                             const std::vector<Box3>& selectedFaceBoxes);

// Reads a HeightsSpec from operation parameters. Keys, for each name in
// {clearance, retract, feed, top, bottom}:
//   "heights.<name>.ref"     string, one of the HeightRef spellings above
//   "heights.<name>.offset"  number, mm (default 0 when the ref is given)
// Defaults when both keys of a height are absent (FreeCAD SetupSheet: safe height = stock
// top + 3 mm, clearance = stock top + 5 mm; reference/04 sample: feed 1 mm above top):
//   clearance = stock_top + 5, retract = stock_top + 3, feed = stock_top + 1, top = stock_top.
// The bottom has no default: it decides how deep the tool goes, so it must be given.
// Errors: missing bottom, unknown ref, wrong value type, offset given without a ref.
Result<HeightsSpec> heightsSpecFromParams(const ParamSet& params);

// Step-down depth sequencing (FreeCAD PathUtils.depth_params).
struct StepDownSpec {
  double maxStepDown = 0.0;   // mm, > 0: largest depth of cut per pass
  double finishStep = 0.0;    // mm, >= 0 and <= maxStepDown: depth of the last pass (0: none)
  bool equalSteps = false;    // spread the roughing passes evenly instead of full steps first
};

// Upper bound on the number of passes stepDownDepths() returns, against runaway inputs
// (a 1e-9 mm step down over 100 mm).
inline constexpr int kMaxStepDownPasses = 10000;

// Z of each pass from first to last, strictly decreasing, below `top`, ending exactly at
// `bottom`. `top` itself is not a pass (it is the material surface). When top == bottom
// (within kHeightTolerance) the single pass is `bottom`. No pass is deeper than maxStepDown
// plus kHeightTolerance (the tolerance keeps 0.3 / 0.1 from adding a sliver pass).
//   Fixed steps (FreeCAD __fixed_steps): top - s, top - 2s, ... while above the roughing
//     floor, then the floor; the last roughing pass takes the remainder.
//   Equal steps (FreeCAD __equal_steps): n = ceil(depth / s) passes of depth / n each.
//   Finish step f > 0: roughing goes down to bottom + f, then one pass at bottom. If f is at
//     least the whole depth, the only pass is bottom.
// Errors: bottom above top, maxStepDown <= 0, finishStep < 0 or > maxStepDown, non-finite
// input, more than kMaxStepDownPasses passes.
Result<std::vector<double>> stepDownDepths(double top, double bottom, const StepDownSpec& spec);

}  // namespace cam::ops
