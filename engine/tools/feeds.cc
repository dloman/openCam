// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
#include "engine/tools/feeds.h"

#include <algorithm>
#include <cmath>
#include <cstdio>

#include "engine/types/units.h"

namespace cam::tools {
namespace {

std::string fmt(const char* format, double a, double b = 0.0, double c = 0.0) {
  char buf[160];
  std::snprintf(buf, sizeof buf, format, a, b, c);
  return buf;
}

double rpmFor(double vc, double d) { return 1000.0 * vc / (kPi * d); }

// Smallest positive limit, or 0 when none is set.
double minLimit(double a, double b) {
  if (a > 0.0 && b > 0.0) return std::min(a, b);
  return a > 0.0 ? a : b;
}

}  // namespace

FeedProcess processFor(CutterShape shape) {
  switch (shape) {
    case CutterShape::kDrill:
    case CutterShape::kSpotDrill:
      return FeedProcess::kDrilling;
    case CutterShape::kTap:
      return FeedProcess::kTapping;
    default:
      return FeedProcess::kMilling;
  }
}

Result<DerivedFeeds> deriveFeeds(const Cutter& cutter, const CuttingData& data,
                                 const Engagement& engagement, const MachineDefinition& machine) {
  const double d = cutter.diameter;
  if (!(d > 0.0)) return makeError(ErrorCode::kInvalidArgument, "cutter diameter must be > 0");
  if (!(data.surfaceSpeed > 0.0))
    return makeError(ErrorCode::kInvalidArgument, "cutting data has no surface speed (Vc)");
  if (engagement.radial < 0.0 || engagement.axial < 0.0)
    return makeError(ErrorCode::kInvalidArgument, "engagement must be >= 0");

  DerivedFeeds out;
  out.process = processFor(cutter.shape);
  out.effectiveDiameter = d;

  // Feed per spindle revolution before limits, and the axis feed limit that applies.
  double perRev = 0.0;
  double feedLimit = 0.0;
  const int z = cutter.flutes;

  switch (out.process) {
    case FeedProcess::kMilling: {
      if (engagement.radial > d)
        return makeError(ErrorCode::kInvalidArgument, "radial engagement exceeds the cutter diameter");
      if (z <= 0) return makeError(ErrorCode::kInvalidArgument, "milling needs the flute count");
      double fz = data.feedPerTooth;
      if (!(fz > 0.0) && data.feedPerRev > 0.0) fz = data.feedPerRev / z;
      if (!(fz > 0.0)) return makeError(ErrorCode::kInvalidArgument, "cutting data has no fz");

      const double r = cutter.shape == CutterShape::kBall ? d / 2.0 : cutter.cornerRadius;
      const double ap = engagement.axial;
      if (r > 0.0 && ap > 0.0 && ap < r)
        out.effectiveDiameter = (d - 2.0 * r) + 2.0 * std::sqrt(2.0 * r * ap - ap * ap);

      const double deff = out.effectiveDiameter;
      const double ae = std::min(engagement.radial, deff);
      if (ae > 0.0 && ae < deff / 2.0) out.chipThinningFactor = deff / (2.0 * std::sqrt(ae * deff - ae * ae));

      perRev = fz * out.chipThinningFactor * z;
      feedLimit = minLimit(machine.x.maxFeed, machine.y.maxFeed);

      if (data.maxRadialRatio > 0.0 && engagement.radial > data.maxRadialRatio * d * (1.0 + 1e-9))
        out.warnings.push_back(fmt("radial engagement %.3f mm exceeds the cutting data limit %.3f mm",
                                   engagement.radial, data.maxRadialRatio * d));
      if (data.maxAxialRatio > 0.0 && ap > data.maxAxialRatio * d * (1.0 + 1e-9))
        out.warnings.push_back(fmt("axial depth %.3f mm exceeds the cutting data limit %.3f mm", ap,
                                   data.maxAxialRatio * d));
      if (cutter.fluteLength > 0.0 && ap > cutter.fluteLength * (1.0 + 1e-9))
        out.warnings.push_back(fmt("axial depth %.3f mm exceeds the flute length %.3f mm", ap,
                                   cutter.fluteLength));
      break;
    }
    case FeedProcess::kDrilling: {
      perRev = data.feedPerRev;
      if (!(perRev > 0.0) && data.feedPerTooth > 0.0 && z > 0) perRev = data.feedPerTooth * z;
      if (!(perRev > 0.0)) return makeError(ErrorCode::kInvalidArgument, "cutting data has no fn");
      feedLimit = machine.z.maxFeed;
      break;
    }
    case FeedProcess::kTapping: {
      perRev = cutter.threadPitch > 0.0 ? cutter.threadPitch : data.feedPerRev;
      if (!(perRev > 0.0)) return makeError(ErrorCode::kInvalidArgument, "tap has no thread pitch");
      if (cutter.threadPitch > 0.0 && data.feedPerRev > 0.0 &&
          std::fabs(data.feedPerRev - cutter.threadPitch) > 1e-9)
        out.warnings.push_back(fmt("cutting data fn %.4f mm ignored: tapping feeds at the pitch %.4f mm",
                                   data.feedPerRev, cutter.threadPitch));
      feedLimit = machine.z.maxFeed;
      break;
    }
  }

  out.rpm = rpmFor(data.surfaceSpeed, out.effectiveDiameter);
  if (machine.maxSpindleRpm > 0.0 && out.rpm > machine.maxSpindleRpm) {
    out.warnings.push_back(fmt("%.0f rpm exceeds the spindle limit; clamped to %.0f rpm", out.rpm,
                               machine.maxSpindleRpm));
    out.rpm = machine.maxSpindleRpm;
    out.rpmLimited = true;
  }
  out.feed = perRev * out.rpm;

  if (feedLimit > 0.0 && out.feed > feedLimit) {
    if (out.process == FeedProcess::kTapping) {
      // Feed must stay exactly pitch x rpm, so slow the spindle down.
      out.warnings.push_back(fmt("tapping feed %.1f mm/min exceeds the Z feed limit; spindle slowed to %.0f rpm",
                                 out.feed, feedLimit / perRev));
      out.rpm = feedLimit / perRev;
      out.rpmLimited = true;
    } else {
      out.warnings.push_back(fmt("feed %.1f mm/min exceeds the axis limit; clamped to %.1f mm/min",
                                 out.feed, feedLimit));
      perRev = feedLimit / out.rpm;
    }
    out.feed = perRev * out.rpm;
    out.feedLimited = true;
  }

  out.feedPerRev = perRev;
  out.feedPerTooth = z > 0 ? perRev / z : 0.0;
  out.surfaceSpeed = kPi * out.effectiveDiameter * out.rpm / 1000.0;
  if (out.process == FeedProcess::kMilling && engagement.radial > 0.0 && engagement.axial > 0.0)
    out.removalRate = engagement.radial * engagement.axial * out.feed / 1000.0;
  return out;
}

Result<CuttingData> cuttingDataFor(const Tool& tool, std::string_view materialGroup) {
  for (const auto& cd : tool.cuttingData)
    if (cd.materialGroup == materialGroup) return cd;
  return makeError(ErrorCode::kNotFound,
                   tool.id.value + ": no cutting data for \"" + std::string(materialGroup) + "\"");
}

}  // namespace cam::tools
