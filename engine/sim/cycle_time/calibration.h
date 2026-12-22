// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
//
// Package V8: calibration hook. Compares cycle-time estimates with stopwatch times measured on
// the shop's Haas (task H5). Reports only: no fitting of model parameters yet. Target from
// tasks/V8.md: estimates within 10 % on at least five shop programs.
#pragma once

#include <string>
#include <vector>

#include "engine/types/result.h"

namespace cam::sim::cycle_time {

struct StopwatchSample {
  std::string program;           // name for the report
  double estimatedSeconds = 0.0; // CycleTimeEstimate::totalSeconds
  double measuredSeconds = 0.0;  // stopwatch, cycle start to M30, > 0
};

struct CalibrationRow {
  std::string program;
  double estimatedSeconds = 0.0;
  double measuredSeconds = 0.0;
  double ratio = 0.0;            // estimated / measured
  double errorPercent = 0.0;     // 100 * (ratio - 1); negative = estimate too short
  bool withinTolerance = false;
};

struct CalibrationReport {
  std::vector<CalibrationRow> rows;   // input order
  double meanRatio = 0.0;
  double worstErrorPercent = 0.0;     // largest |errorPercent|, sign kept
  int withinTolerance = 0;
  // At least kMinCalibrationPrograms rows, all within tolerance.
  bool meetsTarget = false;
};

inline constexpr int kMinCalibrationPrograms = 5;

// tolerance: fraction, e.g. 0.10 for 10 %. kInvalidArgument for an empty list, a measured time
// <= 0, a negative or non-finite estimate, or tolerance <= 0.
Result<CalibrationReport> compareToStopwatch(const std::vector<StopwatchSample>& samples,
                                             double tolerance = 0.10);

}  // namespace cam::sim::cycle_time
