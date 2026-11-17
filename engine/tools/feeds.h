// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
//
// Derived spindle speed and feed (reference/11 section 6). Cutting data stores Vc and fz/fn;
// rpm and feed are always computed here, never stored.
//
//   milling   n = 1000 Vc / (pi D_eff)        vf = fz_adj * z * n
//   drilling  n = 1000 Vc / (pi D)            vf = fn * n
//   tapping   n = 1000 Vc / (pi D)            vf = P * n   (exact, kept exact under limits)
//
// Effective diameter (ball and bull nose at axial depth ap below the corner radius r):
//   D_eff = (D - 2r) + 2 sqrt(2 r ap - ap^2)      (ball: r = D/2, so D_eff = 2 sqrt(D ap - ap^2))
// Radial chip thinning (ae < D_eff / 2): fz_adj = fz * D_eff / (2 sqrt(ae D_eff - ae^2)),
// which holds the maximum chip thickness at fz.
//
// Machine limits: rpm is clamped to maxSpindleRpm (feed follows at the same chip load); the
// feed is then clamped to the axis feed limit (XY for milling, Z for drilling and tapping).
// A tap's feed stays P * n: the rpm is lowered instead. A limit of 0 means unlimited.
#pragma once

#include <string>
#include <string_view>
#include <vector>

#include "engine/types/machine.h"
#include "engine/types/result.h"
#include "engine/types/tool.h"

namespace cam::tools {

struct Engagement {
  double radial = 0.0;  // ae, mm. 0 = full slot (no chip thinning)
  double axial = 0.0;   // ap, mm. 0 = unknown (no effective-diameter correction)
};

enum class FeedProcess { kMilling, kDrilling, kTapping };

struct DerivedFeeds {
  FeedProcess process = FeedProcess::kMilling;
  double rpm = 0.0;
  double feed = 0.0;                // mm/min
  double effectiveDiameter = 0.0;   // mm, the diameter Vc is held at
  double chipThinningFactor = 1.0;  // fz_adj / fz
  double feedPerTooth = 0.0;        // fz_adj actually used at the final feed, mm
  double feedPerRev = 0.0;          // mm/rev at the final feed
  double surfaceSpeed = 0.0;        // Vc actually achieved at the final rpm, m/min
  double removalRate = 0.0;         // Q = ae ap vf / 1000, cm^3/min (milling with ae, ap set)
  bool rpmLimited = false;
  bool feedLimited = false;
  std::vector<std::string> warnings;
};

// Which formula applies to a cutter shape.
FeedProcess processFor(CutterShape shape);

// kInvalidArgument when D, Vc, flutes (milling), fz/fn, or pitch (tapping) are missing, or
// the engagement is negative or wider than the cutter.
Result<DerivedFeeds> deriveFeeds(const Cutter& cutter, const CuttingData& data,
                                 const Engagement& engagement, const MachineDefinition& machine);

// The cutting data entry for a material group (exact match). kNotFound when absent.
Result<CuttingData> cuttingDataFor(const Tool& tool, std::string_view materialGroup);

}  // namespace cam::tools
