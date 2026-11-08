// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
// Machine definition shared by posts and simulation (subset needed through M2).
#pragma once

#include <optional>
#include <string>
#include <vector>

namespace cam {

struct LinearAxisLimits {
  double min = 0.0;             // mm, machine coordinates
  double max = 0.0;
  double maxFeed = 0.0;         // mm/min
  double rapidRate = 0.0;       // mm/min
};

enum class ControllerFamily { kFanuc, kHaas, kLinuxCnc, kGrbl, kSiemens, kHeidenhain };

struct MachineCapabilities {
  std::vector<std::string> cycles;  // supported canned cycles, e.g. "G81", "G83", "G84"
  bool cutterCompensation = true;
  bool arcsIJKIncremental = true;
  double maxArcSweepRad = 0.0;      // 0 = unrestricted
};

struct MachineDefinition {
  std::string name;
  ControllerFamily controller = ControllerFamily::kHaas;
  LinearAxisLimits x, y, z;
  double maxSpindleRpm = 0.0;
  int toolCapacity = 0;
  MachineCapabilities capabilities;
};

}  // namespace cam
