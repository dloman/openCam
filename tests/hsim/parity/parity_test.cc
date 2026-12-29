// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
//
// hsim parity gate (RFC 0011 step 1, card C1): today's Haas results, regenerated, must equal the
// checked-in golden files (tests/hsim/parity/golden/, parity_dump.h). Mode from the environment:
// HSIM_PARITY_MODE unset or "exact": byte for byte; "ignore_messages": message tokens masked on
// both sides (the C8 exception). On a difference the full actual file is written to the test's
// undeclared outputs (TEST_UNDECLARED_OUTPUTS_DIR) for `diff`.
#include <cstdlib>
#include <fstream>
#include <string>

#include "engine/testing/cam_test.h"
#include "engine/testing/data_file.h"
#include "tests/hsim/parity/parity_dump.h"

using namespace cam::hsim::parity;

namespace {

std::string readWorkspaceFile(const std::string& path) { return ::cam::testing::readDataFile(path); }

void fail(const std::string& message) { ::cam::testing::reportFailure(__FILE__, __LINE__, message); }

void check(const std::string& name) {
  const char* modeEnv = std::getenv("HSIM_PARITY_MODE");
  const std::string modeName = modeEnv ? modeEnv : "exact";
  if (modeName != "exact" && modeName != "ignore_messages") {
    fail("HSIM_PARITY_MODE must be exact or ignore_messages, not '" + modeName + "'");
    return;
  }
  const CompareMode mode = modeName == "exact" ? CompareMode::kExact : CompareMode::kIgnoreMessages;
  const std::string expected = readWorkspaceFile("tests/hsim/parity/golden/" + name);
  const std::string actual = makeGoldenFile(name, &readWorkspaceFile);
  CAM_ASSERT(!expected.empty());
  const std::string report = compareGolden(expected, actual, mode);
  if (report.empty()) return;
  std::string where = "(set TEST_UNDECLARED_OUTPUTS_DIR to keep the actual file)";
  if (const char* dir = std::getenv("TEST_UNDECLARED_OUTPUTS_DIR")) {
    const std::string path = std::string(dir) + "/" + name;
    std::ofstream(path, std::ios::binary) << actual;
    where = "actual file written to " + path;
  }
  fail("parity (" + modeName + "): " + name + " differs from the golden file; " + where + "\n" + report +
       "If the change is intended (it needs founder review), run bazel run //tests/hsim/parity:parity_update");
}

}  // namespace

CAM_TEST(HsimParity, GoldenFilesAreListed) { CAM_EXPECT(kGoldenFiles.size() == 4); }
CAM_TEST(HsimParity, HsimCases) { check("hsim_cases.txt"); }
CAM_TEST(HsimParity, LargeProgram) { check("large_program.txt"); }
CAM_TEST(HsimParity, HsimApi) { check("hsim_api.txt"); }
CAM_TEST(HsimParity, InterpreterAlone) { check("interp.txt"); }
