// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
// Reads a test's data file (a file listed in the cc_test's `data`) through Bazel runfiles,
// so it works on Windows, where Bazel does not build a runfiles tree by default and a
// relative path from the test's working directory finds nothing.
//
//   const std::string prog = cam::testing::readDataFile("fixtures/gcode/haas_peck_drill.nc");
//   CAM_ASSERT(!prog.empty());
#pragma once

#include <string>

namespace cam::testing {

// workspacePath is relative to the repository root. Reports a test failure naming the file
// and returns an empty string if it cannot be found or opened.
std::string readDataFile(const std::string& workspacePath);

// Absolute path of a data file, for code that opens files itself (for example a
// GeometryKernel loading a STEP file). Does not check that the file exists.
std::string dataFilePath(const std::string& workspacePath);

}  // namespace cam::testing
