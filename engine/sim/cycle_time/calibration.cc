// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
#include "engine/sim/cycle_time/calibration.h"

#include <cmath>

namespace cam::sim::cycle_time {

Result<CalibrationReport> compareToStopwatch(const std::vector<StopwatchSample>& samples, double tolerance) {
  if (samples.empty()) return makeError(ErrorCode::kInvalidArgument, "no stopwatch samples");
  if (!(tolerance > 0) || !std::isfinite(tolerance))
    return makeError(ErrorCode::kInvalidArgument, "tolerance must be > 0");
  CalibrationReport r;
  double ratioSum = 0.0;
  for (const StopwatchSample& s : samples) {
    if (!(s.measuredSeconds > 0) || !std::isfinite(s.measuredSeconds))
      return makeError(ErrorCode::kInvalidArgument, s.program + ": measured time must be > 0");
    if (!(s.estimatedSeconds >= 0) || !std::isfinite(s.estimatedSeconds))
      return makeError(ErrorCode::kInvalidArgument, s.program + ": estimate must be >= 0");
    CalibrationRow row;
    row.program = s.program;
    row.estimatedSeconds = s.estimatedSeconds;
    row.measuredSeconds = s.measuredSeconds;
    row.ratio = s.estimatedSeconds / s.measuredSeconds;
    row.errorPercent = 100.0 * (row.ratio - 1.0);
    row.withinTolerance = std::fabs(row.ratio - 1.0) <= tolerance + 1e-12;
    if (row.withinTolerance) ++r.withinTolerance;
    if (r.rows.empty() || std::fabs(row.errorPercent) > std::fabs(r.worstErrorPercent))
      r.worstErrorPercent = row.errorPercent;
    ratioSum += row.ratio;
    r.rows.push_back(row);
  }
  r.meanRatio = ratioSum / static_cast<double>(r.rows.size());
  r.meetsTarget = static_cast<int>(r.rows.size()) >= kMinCalibrationPrograms &&
                  r.withinTolerance == static_cast<int>(r.rows.size());
  return r;
}

}  // namespace cam::sim::cycle_time
