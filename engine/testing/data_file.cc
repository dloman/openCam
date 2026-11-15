// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
#include "engine/testing/data_file.h"

#include <fstream>
#include <memory>
#include <sstream>

#include "engine/testing/cam_test.h"
#include "rules_cc/cc/runfiles/runfiles.h"

namespace cam::testing {

namespace {

using rules_cc::cc::runfiles::Runfiles;

// "_main" is the canonical runfiles name of the root module's repository.
constexpr const char* kMainRepo = "_main/";

const Runfiles* runfiles(std::string* error) {
  static const std::unique_ptr<Runfiles> r(Runfiles::CreateForTest(error));
  return r.get();
}

}  // namespace

std::string dataFilePath(const std::string& workspacePath) {
  std::string error;
  const Runfiles* r = runfiles(&error);
  if (r == nullptr) {
    reportFailure(__FILE__, __LINE__, "cannot initialize runfiles: " + error);
    return {};
  }
  return r->Rlocation(kMainRepo + workspacePath);
}

std::string readDataFile(const std::string& workspacePath) {
  const std::string resolved = dataFilePath(workspacePath);
  if (resolved.empty()) return {};
  std::ifstream f(resolved, std::ios::binary);
  if (!f) {
    reportFailure(__FILE__, __LINE__,
                  "cannot open data file " + workspacePath + " (resolved to '" + resolved +
                      "'); is it in the test's data attribute?");
    return {};
  }
  std::stringstream ss;
  ss << f.rdbuf();
  return ss.str();
}

}  // namespace cam::testing
