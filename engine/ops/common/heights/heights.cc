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
// What is kept from FreeCAD: the order checks of checkDepths() (final depth not above start
// depth, start depth not above safe height, safe height not above clearance), the selection
// depths of updateDepths() (deepest allowed cut is the shallowest selected face bottom), the
// SetupSheet default offsets, and the pass sequence of depth_params (full steps from the top,
// remainder at the bottom, optional equal steps and finish step). What is new: an explicit
// feed height between retract and top (reference/04), references other than the stock
// (reference/04 height reference system), a check that the clearance clears the stock, and
// errors instead of log messages.
#include "engine/ops/common/heights/heights.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <sstream>
#include <string>
#include <utility>

namespace cam::ops {
namespace {

struct RefName {
  HeightRef ref;
  const char* name;
};

constexpr std::array<RefName, 7> kRefNames{{
    {HeightRef::kWcs, "wcs"},
    {HeightRef::kStockTop, "stock_top"},
    {HeightRef::kStockBottom, "stock_bottom"},
    {HeightRef::kModelTop, "model_top"},
    {HeightRef::kModelBottom, "model_bottom"},
    {HeightRef::kSelectionTop, "selection_top"},
    {HeightRef::kSelectionBottom, "selection_bottom"},
}};

Error invalid(const std::string& message) { return makeError(ErrorCode::kInvalidArgument, message); }

std::string fmt(double v) {
  std::ostringstream os;
  os << v;
  return os.str();
}

// `a` is above `b` by more than the tolerance.
bool above(double a, double b) { return a > b + kHeightTolerance; }

Result<double> resolveOne(const char* name, const HeightSpec& spec, const HeightReferences& refs) {
  if (!std::isfinite(spec.offset)) return invalid(std::string(name) + " height: offset is not finite");
  double base = 0.0;
  switch (spec.ref) {
    case HeightRef::kWcs: base = 0.0; break;
    case HeightRef::kStockTop: base = refs.stockTop; break;
    case HeightRef::kStockBottom: base = refs.stockBottom; break;
    case HeightRef::kModelTop: base = refs.modelTop; break;
    case HeightRef::kModelBottom: base = refs.modelBottom; break;
    case HeightRef::kSelectionTop:
    case HeightRef::kSelectionBottom: {
      // A height relative to a selection that does not exist has no meaning; falling back
      // to another reference would silently move the tool, so refuse.
      const auto& sel = spec.ref == HeightRef::kSelectionTop ? refs.selectionTop : refs.selectionBottom;
      if (!sel) {
        return invalid(std::string(name) + " height is relative to " + toString(spec.ref) +
                       " but no faces are selected");
      }
      base = *sel;
      break;
    }
  }
  return base + spec.offset;
}

Status checkReferences(const HeightReferences& r) {
  const double vals[] = {r.stockTop, r.stockBottom, r.modelTop, r.modelBottom};
  for (double v : vals)
    if (!std::isfinite(v)) return invalid("height references: stock and model Z must be finite");
  if (r.selectionTop.has_value() != r.selectionBottom.has_value())
    return invalid("height references: selection top and bottom must be given together");
  if (r.selectionTop && (!std::isfinite(*r.selectionTop) || !std::isfinite(*r.selectionBottom)))
    return invalid("height references: selection Z must be finite");
  if (above(r.stockBottom, r.stockTop))
    return invalid("height references: stock bottom (" + fmt(r.stockBottom) + ") is above stock top (" +
                   fmt(r.stockTop) + ")");
  if (above(r.modelBottom, r.modelTop))
    return invalid("height references: model bottom (" + fmt(r.modelBottom) + ") is above model top (" +
                   fmt(r.modelTop) + ")");
  if (r.selectionTop && above(*r.selectionBottom, *r.selectionTop))
    return invalid("height references: selection bottom (" + fmt(*r.selectionBottom) +
                   ") is above selection top (" + fmt(*r.selectionTop) + ")");
  return Status::Ok();
}

// Error unless lower <= upper (within tolerance). `why` says what goes wrong otherwise.
Status requireOrder(const char* lowerName, double lower, const char* upperName, double upper,
                    const char* why) {
  if (!above(lower, upper)) return Status::Ok();
  return invalid(std::string(lowerName) + " height (" + fmt(lower) + ") is above " + upperName +
                 " height (" + fmt(upper) + "): " + why);
}

}  // namespace

const char* toString(HeightRef ref) {
  for (const auto& rn : kRefNames)
    if (rn.ref == ref) return rn.name;
  return "unknown";
}

std::optional<HeightRef> heightRefFromString(const std::string& s) {
  for (const auto& rn : kRefNames)
    if (s == rn.name) return rn.ref;
  return std::nullopt;
}

Result<Heights> resolveHeights(const HeightsSpec& spec, const HeightReferences& refs) {
  if (Status s = checkReferences(refs); !s.ok()) return s.error();

  Heights h;
  const std::pair<const char*, std::pair<const HeightSpec*, double*>> items[] = {
      {"clearance", {&spec.clearance, &h.clearance}}, {"retract", {&spec.retract, &h.retract}},
      {"feed", {&spec.feed, &h.feed}},                {"top", {&spec.top, &h.top}},
      {"bottom", {&spec.bottom, &h.bottom}},
  };
  for (const auto& [name, io] : items) {
    auto v = resolveOne(name, *io.first, refs);
    if (!v.ok()) return v.error();
    *io.second = v.value();
  }

  // Order rules, checked from the bottom up so the first message names the lowest problem.
  // Equal heights are allowed everywhere (a zero-depth cut, or retracting to clearance).
  //
  // bottom <= top: FreeCAD checkDepths "Final depth is above start depth". A bottom above
  // the top would cut upwards from nothing; step-down sequencing has no passes.
  if (Status s = requireOrder("bottom", h.bottom, "top", h.top,
                              "the final depth must not be above the top of material");
      !s.ok())
    return s.error();
  // top <= feed: the tool rapids down to the feed height, so a feed height below the top of
  // material is a rapid into material. (reference/04: feed height is "above top"; FreeCAD
  // has no feed height and checks start depth against safe height instead, which this rule
  // and the next imply.)
  if (Status s = requireOrder("top", h.top, "feed", h.feed,
                              "the tool would rapid below the top of material");
      !s.ok())
    return s.error();
  // feed <= retract: the rapid goes from the retract height down to the feed height; the
  // other way round the "rapid down" would be a move up and the feed would start in the air
  // above the rapid plane, which is never intended.
  if (Status s = requireOrder("feed", h.feed, "retract", h.retract,
                              "the rapid down from retract must end at or above the feed height");
      !s.ok())
    return s.error();
  // retract <= clearance: FreeCAD checkDepths "Safe height is above clearance height".
  // Clearance is the highest, always-safe plane; a retract above it would make moves at
  // clearance less safe than moves within the operation.
  if (Status s = requireOrder("retract", h.retract, "clearance", h.clearance,
                              "clearance must be the highest height");
      !s.ok())
    return s.error();
  // stockTop <= clearance: moves at clearance are assumed collision free (FreeCAD
  // depth_params: "Rapid moves at clearance height are always assumed to be safe"), which is
  // false if the clearance plane passes through the raw stock. (It must also clear fixtures,
  // reference/10; the engine has no fixture model here, so that stays with the user.)
  if (above(refs.stockTop, h.clearance)) {
    return invalid("clearance height (" + fmt(h.clearance) + ") is below the stock top (" +
                   fmt(refs.stockTop) + "): rapids at clearance would pass through the stock");
  }

  // Legal but worth a warning. A retract below the stock top is used to save time inside a
  // pocket, but a rapid across the part at that height can hit uncut stock (reference/10:
  // linking must then use clearance). A bottom below the stock bottom cuts into whatever is
  // under the stock (common for through cuts with a spoilboard, fatal on a vise).
  if (h.retract < refs.stockTop - kHeightTolerance) {
    h.warnings.push_back("retract height (" + fmt(h.retract) + ") is below the stock top (" +
                         fmt(refs.stockTop) + "): rapids at retract can hit uncut stock");
  }
  if (h.bottom < refs.stockBottom - kHeightTolerance) {
    h.warnings.push_back("bottom height (" + fmt(h.bottom) + ") is below the stock bottom (" +
                         fmt(refs.stockBottom) + "): the tool cuts below the stock");
  }
  return h;
}

Box3 boxInFrame(const Box3& parentBox, const Frame& frame) {
  Box3 out;
  if (parentBox.empty()) return out;
  for (int i = 0; i < 8; ++i) {
    const Vec3 corner{(i & 1) ? parentBox.max.x : parentBox.min.x,
                      (i & 2) ? parentBox.max.y : parentBox.min.y,
                      (i & 4) ? parentBox.max.z : parentBox.min.z};
    out.expand(frame.toLocal(corner));
  }
  return out;
}

Result<HeightReferences> referencesFromBoxes(const Box3& stockBox, const Box3& modelBox,
                                             const std::vector<Box3>& selectedFaceBoxes) {
  auto finiteBox = [](const Box3& b) {
    return !b.empty() && std::isfinite(b.min.z) && std::isfinite(b.max.z);
  };
  if (!finiteBox(stockBox)) return invalid("height references: stock box is empty or not finite");
  if (!finiteBox(modelBox)) return invalid("height references: model box is empty or not finite");

  HeightReferences r;
  r.stockTop = stockBox.max.z;
  r.stockBottom = stockBox.min.z;
  r.modelTop = modelBox.max.z;
  r.modelBottom = modelBox.min.z;
  for (std::size_t i = 0; i < selectedFaceBoxes.size(); ++i) {
    const Box3& f = selectedFaceBoxes[i];
    if (!finiteBox(f))
      return invalid("height references: selected face box " + std::to_string(i) + " is empty or not finite");
    // FreeCAD updateDepths: zmax = max(fbb.ZMax), zmin = max(faceZmin(bb, fbb)).
    r.selectionTop = r.selectionTop ? std::max(*r.selectionTop, f.max.z) : f.max.z;
    r.selectionBottom = r.selectionBottom ? std::max(*r.selectionBottom, f.min.z) : f.min.z;
  }
  return r;
}

Result<HeightsSpec> heightsSpecFromParams(const ParamSet& params) {
  HeightsSpec spec;
  spec.clearance = {HeightRef::kStockTop, 5.0};
  spec.retract = {HeightRef::kStockTop, 3.0};
  spec.feed = {HeightRef::kStockTop, 1.0};
  spec.top = {HeightRef::kStockTop, 0.0};

  const std::pair<const char*, HeightSpec*> items[] = {
      {"clearance", &spec.clearance}, {"retract", &spec.retract}, {"feed", &spec.feed},
      {"top", &spec.top},             {"bottom", &spec.bottom},
  };
  for (const auto& [name, out] : items) {
    const std::string refKey = std::string("heights.") + name + ".ref";
    const std::string offKey = std::string("heights.") + name + ".offset";
    const bool hasRef = params.has(refKey), hasOff = params.has(offKey);
    if (!hasRef && !hasOff) {
      if (out == &spec.bottom) return invalid("missing parameter " + refKey + ": the bottom height has no default");
      continue;
    }
    if (!hasRef) return invalid("parameter " + offKey + " is given without " + refKey);
    const auto refStr = params.getString(refKey);
    if (!refStr) return invalid("parameter " + refKey + " must be a string");
    const auto ref = heightRefFromString(*refStr);
    if (!ref) {
      return invalid("parameter " + refKey + ": unknown reference '" + *refStr +
                     "' (expected wcs, stock_top, stock_bottom, model_top, model_bottom, "
                     "selection_top or selection_bottom)");
    }
    double offset = 0.0;
    if (hasOff) {
      const auto v = params.getDouble(offKey);
      if (!v) return invalid("parameter " + offKey + " must be a number");
      if (!std::isfinite(*v)) return invalid("parameter " + offKey + " must be finite");
      offset = *v;
    }
    *out = HeightSpec{*ref, offset};
  }
  return spec;
}

Result<std::vector<double>> stepDownDepths(double top, double bottom, const StepDownSpec& spec) {
  if (!std::isfinite(top) || !std::isfinite(bottom) || !std::isfinite(spec.maxStepDown) ||
      !std::isfinite(spec.finishStep))
    return invalid("step down: inputs must be finite");
  if (above(bottom, top))
    return invalid("step down: bottom (" + fmt(bottom) + ") is above top (" + fmt(top) + ")");
  if (!(spec.maxStepDown > 0.0))
    return invalid("step down: maximum step down (" + fmt(spec.maxStepDown) + ") must be positive");
  if (spec.finishStep < 0.0)
    return invalid("step down: finish step (" + fmt(spec.finishStep) + ") must not be negative");
  // FreeCAD depth_params: "z_finish_step must be less than step_down".
  if (spec.finishStep > spec.maxStepDown)
    return invalid("step down: finish step (" + fmt(spec.finishStep) + ") is larger than the maximum step down (" +
                   fmt(spec.maxStepDown) + ")");

  const double depth = top - bottom;
  // Zero depth (within tolerance): one pass at the bottom (FreeCAD returns [final_depth]).
  if (depth <= kHeightTolerance) return std::vector<double>{bottom};

  // Roughing floor: the last roughing pass. With a finish step the roughing stops that far
  // above the bottom; if the finish step covers the whole depth, there is no roughing.
  const double floor = bottom + spec.finishStep;
  const double roughDepth = top - floor;

  // Roughing passes (rounded like the equal-step count) plus the finish pass.
  const double passEstimate = std::ceil((roughDepth - kHeightTolerance) / spec.maxStepDown) +
                              (spec.finishStep > 0.0 ? 1.0 : 0.0);
  if (passEstimate > kMaxStepDownPasses)
    return invalid("step down: " + fmt(passEstimate) + " passes exceed the limit of " +
                   std::to_string(kMaxStepDownPasses));

  std::vector<double> z;
  if (roughDepth > kHeightTolerance) {
    if (spec.equalSteps) {
      // n equal passes, each no deeper than maxStepDown. The tolerance keeps an exact
      // multiple (10 / 2.5) from rounding up to an extra pass.
      const int n = static_cast<int>(std::ceil((roughDepth - kHeightTolerance) / spec.maxStepDown));
      for (int k = 1; k < n; ++k) z.push_back(top - roughDepth * k / n);
    } else {
      // Full steps from the top, each computed from the top (no accumulated error), while
      // clearly above the floor; the floor pass then takes the remainder.
      for (int k = 1;; ++k) {
        const double zk = top - k * spec.maxStepDown;
        if (!above(zk, floor)) break;
        z.push_back(zk);
      }
    }
    z.push_back(floor);
  }
  // The final pass is exactly the bottom. Skip it only if the floor already is the bottom
  // (no finish step) so no pass is repeated.
  if (z.empty() || above(z.back(), bottom)) z.push_back(bottom);
  else z.back() = bottom;
  return z;
}

}  // namespace cam::ops
