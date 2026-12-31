// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
//
// RFC 0011 cards C5 and C5a: the fixture setup files are version 4 (converted by
// tools/hsim:convert_v3_to_v4), and their version 3 originals are kept in fixtures/hsim/v3/.
// This test proves the conversion changed nothing a run can see:
//
//  * Parity: every golden file is made again with each fixture that has a /3 original read as
//    that original (machine files then run the Haas classic dialect from their /3
//    controller_profile, not from a profile file), and must equal the checked-in golden byte for
//    byte, once the one rename the conversion makes is applied to the dump: placeholder fields
//    "controller_profile.<key>" of a /3 file are "controller_settings.<key>" in its /4 form (the
//    setup panel and the placeholder messages quote them). The K1 is not replaced: its /3
//    original names no profile hsim has (controller "fanuc"), its /4 file was written by hand
//    and names the placeholder profile controllers/infimaker_k1.controller.json.
//  * Each converted fixture is exactly what the converter makes of its /3 original (the profile
//    path written relative to the fixture's own directory).
#include <cctype>
#include <string>
#include <vector>

#include "engine/sim/setup/convert_v3.h"
#include "engine/sim/setup/hsim_setup.h"
#include "engine/sim/setup/v3_dialect.h"
#include "engine/testing/cam_test.h"
#include "engine/testing/data_file.h"
#include "tests/hsim/parity/parity_dump.h"

using namespace cam::hsim::parity;
namespace su = ::cam::sim::setup;

namespace {

// Fixture files converted from a /3 original kept in fixtures/hsim/v3/ under the same base name.
const std::vector<std::string> kConverted = {
    "fixtures/hsim/machines/test_vmc.machine.json",
    "fixtures/hsim/machines/shop_haas_vmc.machine.json",
    "fixtures/hsim/fusion/test_vmc_inch_g53.machine.json",
    "tests/hsim/machines/test_vmc_inch.machine.json",
    "tests/hsim/machines/test_vmc_setting52.machine.json",
    "tests/hsim/machines/test_vmc_tc_xy.machine.json",
    "fixtures/hsim/jobs/vise_basic.job.json",
    "fixtures/hsim/jobs/vise_tall.job.json",
    "fixtures/hsim/jobs/clamps_plate.job.json",
    "fixtures/hsim/jobs/shop_template.job.json",
    "fixtures/hsim/jobs/shop_vacuum_template.job.json",
};

int gReplaced = 0;

bool endsWith(const std::string& s, const std::string& tail) {
  return s.size() >= tail.size() && s.compare(s.size() - tail.size(), tail.size(), tail) == 0;
}

std::string originalOf(const std::string& path) {
  return "fixtures/hsim/v3/" + path.substr(path.rfind('/') + 1);
}

// The workspace file, a converted fixture replaced by its /3 original.
std::string readOriginal(const std::string& path) {
  for (const std::string& c : kConverted)
    if (c == path) {
      ++gReplaced;
      return ::cam::testing::readDataFile(originalOf(path));
    }
  return ::cam::testing::readDataFile(path);
}

void check(const std::string& name) {
  const std::string expected = ::cam::testing::readDataFile("tests/hsim/parity/golden/" + name);
  CAM_ASSERT(!expected.empty());
  std::string actual = makeGoldenFile(name, &readOriginal);
  // Only the setting names a /3 file has (the interpreter's own messages name keys such as
  // controller_profile.tcpc that no file has yet; their wording is card C8's).
  auto v3 = su::parseMachineFile(::cam::testing::readDataFile("fixtures/hsim/v3/test_vmc.machine.json"));
  CAM_ASSERT(v3.ok());
  for (const auto& [key, value] : su::v3Settings(v3.value())) {
    const std::string from = "controller_profile." + key, to = "controller_settings." + key;
    std::size_t at = actual.find(from);
    while (at != std::string::npos) {
      const std::size_t end = at + from.size();
      if (end < actual.size() && (std::isalnum(static_cast<unsigned char>(actual[end])) || actual[end] == '_')) {
        at = actual.find(from, end);  // a longer key
        continue;
      }
      actual.replace(at, from.size(), to);
      at = actual.find(from, at + to.size());
    }
  }
  const std::string report = compareGolden(expected, actual, CompareMode::kExact);
  if (!report.empty())
    ::cam::testing::reportFailure(__FILE__, __LINE__, "parity of the /3 originals: " + name + "\n" + report);
}

}  // namespace

CAM_TEST(HsimParityV4, FixturesAreTheConvertersOutput) {
  const std::string profile = ::cam::testing::readDataFile("controllers/haas_classic.controller.json");
  CAM_ASSERT(!profile.empty());
  for (const std::string& path : kConverted) {
    const std::string original = ::cam::testing::readDataFile(originalOf(path));
    const std::string committed = ::cam::testing::readDataFile(path);
    CAM_ASSERT(!original.empty() && !committed.empty());
    // From the fixture's directory back to the workspace root.
    std::string up;
    for (char c : path)
      if (c == '/') up += "../";
    auto converted = endsWith(path, ".machine.json")
                         ? su::convertMachineText(original, up + "controllers/haas_classic.controller.json", profile)
                         : su::convertJobText(original);
    if (!converted.ok()) {
      ::cam::testing::reportFailure(__FILE__, __LINE__, path + ": " + converted.error().message);
      continue;
    }
    if (converted.value() != committed)
      ::cam::testing::reportFailure(__FILE__, __LINE__, path + ": not the converter's output of " + originalOf(path));
  }
}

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
CAM_TEST(HsimParityV4, OriginalsWereRead) { CAM_EXPECT(gReplaced > 0); }
