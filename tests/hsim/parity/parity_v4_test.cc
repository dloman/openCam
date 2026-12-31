// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
//
// RFC 0011 card C5: parity holds for the /4 conversions of the fixture machine files. Every golden
// file is made again with each hsim.machine/3 Haas file read as its hsim.machine/4 form
// (toVersion4, naming controllers/haas_classic.controller.json by its path from the machine file,
// which the harness loads and attaches like any caller) and must equal the checked-in golden byte
// for byte, once the one rename the conversion makes is undone in the dump: placeholder fields
// "controller_settings.<key>" are "controller_profile.<key>" in the /3 file (the setup panel and
// the placeholder messages quote them). A /3 file whose controller is not Haas (the K1
// placeholder) has no /4 form (toVersion4 refuses it) and is read as it is.
#include <string>

#include "engine/sim/setup/hsim_setup.h"
#include "engine/testing/cam_test.h"
#include "engine/testing/data_file.h"
#include "tests/hsim/parity/parity_dump.h"

using namespace cam::hsim::parity;
namespace su = ::cam::sim::setup;

namespace {

int gConverted = 0;

bool endsWith(const std::string& s, const std::string& tail) {
  return s.size() >= tail.size() && s.compare(s.size() - tail.size(), tail.size(), tail) == 0;
}

// The workspace file, a /3 Haas machine file replaced by its /4 form.
std::string readConverted(const std::string& path) {
  const std::string text = ::cam::testing::readDataFile(path);
  if (!endsWith(path, ".machine.json")) return text;
  auto v3 = su::parseMachineFile(text);
  if (!v3.ok() || v3.value().version != 3) return text;
  // From the machine file's directory back to the workspace root.
  std::string up;
  for (char c : path)
    if (c == '/') up += "../";
  auto v4 = su::toVersion4(v3.value(), up + "controllers/haas_classic.controller.json");
  if (!v4.ok()) return text;  // not a Haas file: no /4 form
  ++gConverted;
  return su::writeMachineFile(v4.value());
}

void check(const std::string& name) {
  const std::string expected = ::cam::testing::readDataFile("tests/hsim/parity/golden/" + name);
  CAM_ASSERT(!expected.empty());
  std::string actual = makeGoldenFile(name, &readConverted);
  const std::string from = "controller_settings.", to = "controller_profile.";
  for (std::size_t at = actual.find(from); at != std::string::npos; at = actual.find(from, at + to.size()))
    actual.replace(at, from.size(), to);
  const std::string report = compareGolden(expected, actual, CompareMode::kExact);
  if (!report.empty())
    ::cam::testing::reportFailure(__FILE__, __LINE__, "parity of the /4 conversions: " + name + "\n" + report);
}

}  // namespace

CAM_TEST(HsimParityV4, ResolveRelativePath) {
  CAM_EXPECT(su::resolveRelativePath("fixtures/hsim/machines/a.json", "../../../controllers/x.json") ==
             "controllers/x.json");
  CAM_EXPECT(su::resolveRelativePath("a.json", "./b/../c.json") == "c.json");
  CAM_EXPECT(su::resolveRelativePath("a/b.json", "../../c.json") == "../c.json");
  CAM_EXPECT(su::resolveRelativePath("a/b.json", "/abs/c.json") == "/abs/c.json");
}

CAM_TEST(HsimParityV4, HsimCases) { check("hsim_cases.txt"); }
CAM_TEST(HsimParityV4, LargeProgram) { check("large_program.txt"); }
CAM_TEST(HsimParityV4, HsimApi) { check("hsim_api.txt"); }
CAM_TEST(HsimParityV4, InterpreterAlone) { check("interp.txt"); }
CAM_TEST(HsimParityV4, FilesWereConverted) { CAM_EXPECT(gConverted > 0); }
