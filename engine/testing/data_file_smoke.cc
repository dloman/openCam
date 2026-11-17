// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
// data_file.h for tools/dev/smoke_build.sh only (no Bazel, so no runfiles library). The smoke
// build runs tests from the repository root, so workspace paths are valid relative paths.
// Bazel targets use data_file.cc.
#include <fstream>
#include <sstream>

#include "engine/testing/cam_test.h"
#include "engine/testing/data_file.h"

namespace cam::testing {

std::string dataFilePath(const std::string& workspacePath) { return workspacePath; }

std::string readDataFile(const std::string& workspacePath) {
  std::ifstream in(workspacePath, std::ios::binary);
  if (!in) {
    reportFailure(__FILE__, __LINE__, "cannot open data file " + workspacePath);
    return {};
  }
  std::ostringstream ss;
  ss << in.rdbuf();
  return ss.str();
}

}  // namespace cam::testing
