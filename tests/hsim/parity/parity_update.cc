// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
//
// Rewrites the hsim parity golden files (parity_dump.h) from the working tree:
//   bazel run //tests/hsim/parity:parity_update [-- OUT_DIR]
// Inputs are read from the workspace (BUILD_WORKSPACE_DIRECTORY, set by bazel run). Without
// OUT_DIR the files go to tests/hsim/parity/golden/ in the workspace. A golden change needs
// founder review: say why in the commit message. With OUT_DIR (absolute) nothing in the workspace
// changes, so `diff -r tests/hsim/parity/golden OUT_DIR` shows what a change would do.
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <sstream>
#include <string>

#include "tests/hsim/parity/parity_dump.h"

namespace {

std::string gRoot;

std::string readWorkspaceFile(const std::string& path) {
  std::ifstream f(gRoot + "/" + path, std::ios::binary);
  if (!f) return "";
  std::stringstream ss;
  ss << f.rdbuf();
  return ss.str();
}

}  // namespace

int main(int argc, char** argv) {
  const char* ws = std::getenv("BUILD_WORKSPACE_DIRECTORY");
  if (ws == nullptr) {
    std::fprintf(stderr, "run with: bazel run //tests/hsim/parity:parity_update [-- OUT_DIR]\n");
    return 2;
  }
  gRoot = ws;
  const std::string out = argc > 1 ? argv[1] : gRoot + "/tests/hsim/parity/golden";
  for (const std::string& name : cam::hsim::parity::kGoldenFiles) {
    const std::string text = cam::hsim::parity::makeGoldenFile(name, &readWorkspaceFile);
    std::ofstream f(out + "/" + name, std::ios::binary);
    f << text;
    if (!f) {
      std::fprintf(stderr, "cannot write %s/%s\n", out.c_str(), name.c_str());
      return 1;
    }
    std::printf("%s/%s: %zu bytes\n", out.c_str(), name.c_str(), text.size());
  }
  return 0;
}
