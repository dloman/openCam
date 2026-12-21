// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
//
// hsim release-gate runner (task V9). Loads tests/hsim/manifest.json (with the V7 machine and job
// files it names) and:
// - checks the manifest covers every fault class V9 names and every case is well formed;
// - runs every *available* fault case (all cards in `needs` are linked here) and fails unless the
//   expected issue is reported on the expected line;
// - lists every pending case as "PENDING (needs ...)" with what today's pipeline says, and fails
//   if a pending case's `today` expectation (it must keep failing closed) no longer holds;
// - fails if any clean program reports an issue;
// - checks that results are identical when run twice.
// A pending case never counts as a pass: the V9 gate needs zero pending cases.
#include <algorithm>
#include <cstdio>
#include <string>

#include "engine/testing/cam_test.h"
#include "engine/testing/data_file.h"
#include "tests/hsim/fault_set.h"

using namespace cam;
using namespace cam::hsim;

namespace {

std::string readWorkspaceFile(const std::string& path) { return ::cam::testing::readDataFile(path); }

void fail(const std::string& message) { ::cam::testing::reportFailure(__FILE__, __LINE__, message); }

std::string join(const std::vector<std::string>& v) {
  std::string s;
  for (std::size_t i = 0; i < v.size(); ++i) s += (i ? ", " : "") + v[i];
  return s;
}

const Manifest* manifest() {
  static const Result<Manifest> m = loadManifest(&readWorkspaceFile);
  if (!m.ok()) {
    fail("manifest: " + m.error().message);
    return nullptr;
  }
  return &m.value();
}

}  // namespace

CAM_TEST(HsimFaultSet, ManifestCoversEveryV9FaultClass) {
  const Manifest* m = manifest();
  CAM_ASSERT(m != nullptr);
  // The fault classes listed in tasks/V9.md. Removing a case from the manifest fails here.
  const std::vector<std::string> required = {
      "rapid_into_stock",       "rapid_through_vise_jaw",   "rapid_through_clamp",     "holder_into_pocket_wall",
      "shank_above_flutes",     "spindle_nose_into_vise",   "z_overtravel_wrong_h",    "x_overtravel_wrong_g54",
      "g43_without_h",          "wrong_d_on_comp",          "comp_gouge_inside_corner", "spindle_off_feeding",
      "feed_missing",           "g91_left_on",              "arc_wrong_plane",         "inch_program_metric_setup",
      "peck_past_hole_bottom",  "subprogram_not_found",     "unknown_code"};
  for (const auto& r : required) {
    bool found = false;
    for (const auto& c : m->faults) found = found || c.fault == r;
    if (!found) fail("no fault case for '" + r + "'");
  }
  CAM_EXPECT(m->clean.size() >= 3);
}

CAM_TEST(HsimFaultSet, EverySetupLoads) {
  const Manifest* m = manifest();
  CAM_ASSERT(m != nullptr);
  for (const auto& c : m->faults) {
    auto s = loadSetupForCase(&readWorkspaceFile, *m, c);
    if (!s.ok()) fail(c.id + ": " + s.error().message);
  }
  for (const auto& c : m->clean) {
    auto s = loadSetup(&readWorkspaceFile, m->machine, c.job);
    if (!s.ok()) fail(c.id + ": " + s.error().message);
  }
}

CAM_TEST(HsimFaultSet, AvailableFaultsAreDetectedOnTheirLine) {
  const Manifest* m = manifest();
  CAM_ASSERT(m != nullptr);
  int detected = 0, available = 0;
  for (const auto& c : m->faults) {
    if (!c.available()) continue;
    ++available;
    auto setup = loadSetupForCase(&readWorkspaceFile, *m, c);
    if (!setup.ok()) { fail(c.id + ": " + setup.error().message); continue; }
    const auto findings = runToday(c.programText, setup.value());
    if (matches(findings, c.expect)) {
      ++detected;
      std::printf("  DETECTED %s %-44s %s at line %d (by %s)\n", c.id.c_str(), c.title.c_str(), c.expect.kind.c_str(),
                  c.expect.line, c.detectedBy.c_str());
    } else {
      std::printf("  MISSED   %s %-44s expected %s at line %d, got: %s\n", c.id.c_str(), c.title.c_str(),
                  c.expect.kind.c_str(), c.expect.line, describe(findings).c_str());
      fail(c.id + " (" + c.title + ") not detected: expected " + c.expect.kind + " at line " +
           std::to_string(c.expect.line) + ", got: " + describe(findings));
    }
  }
  std::printf("  available fault cases: %d of %zu, detected %d\n", available, m->faults.size(), detected);
  CAM_EXPECT(available > 0);
}

CAM_TEST(HsimFaultSet, PendingFaultsAreListedAndStillFailClosedWhereStated) {
  const Manifest* m = manifest();
  CAM_ASSERT(m != nullptr);
  int pending = 0, failClosed = 0, silent = 0;
  for (const auto& c : m->faults) {
    if (c.available()) continue;
    ++pending;
    auto setup = loadSetupForCase(&readWorkspaceFile, *m, c);
    if (!setup.ok()) { fail(c.id + ": " + setup.error().message); continue; }
    const auto findings = runToday(c.programText, setup.value());
    std::string today;
    if (findings.empty()) {
      ++silent;
      today = "today: NO ISSUE (silent pass)";
    } else {
      ++failClosed;
      today = "today: " + describe(findings);
    }
    std::printf("  PENDING  %s %-44s needs %s; wants %s at line %d; %s\n", c.id.c_str(), c.title.c_str(),
                join(c.missingCards()).c_str(), c.expect.kind.c_str(), c.expect.line, today.c_str());
    if (c.today && !matches(findings, *c.today))
      fail(c.id + ": today's pipeline no longer reports " + c.today->kind + " at line " + std::to_string(c.today->line) +
           " (got: " + describe(findings) + "). It must fail closed until " + join(c.missingCards()) + " lands.");
  }
  std::printf("  pending fault cases: %d (today %d fail closed with some issue, %d pass silently)\n", pending,
              failClosed, silent);
}

CAM_TEST(HsimFaultSet, CleanProgramsReportNoIssues) {
  const Manifest* m = manifest();
  CAM_ASSERT(m != nullptr);
  for (const auto& c : m->clean) {
    auto setup = loadSetup(&readWorkspaceFile, m->machine, c.job);
    if (!setup.ok()) { fail(c.id + ": " + setup.error().message); continue; }
    const auto findings = runToday(c.programText, setup.value());
    std::printf("  CLEAN    %s %-44s %s\n", c.id.c_str(), c.title.c_str(), describe(findings).c_str());
    if (!findings.empty()) fail(c.id + " (" + c.title + ") is clean but reported: " + describe(findings));
  }
}

CAM_TEST(HsimFaultSet, ResultsAreDeterministic) {
  const Manifest* m = manifest();
  CAM_ASSERT(m != nullptr);
  for (const auto& c : m->faults) {
    auto setup = loadSetupForCase(&readWorkspaceFile, *m, c);
    if (!setup.ok()) continue;  // reported by EverySetupLoads
    if (!(runToday(c.programText, setup.value()) == runToday(c.programText, setup.value())))
      fail(c.id + ": findings differ between two runs");
  }
}

CAM_TEST(HsimFaultSet, OverridesEditTheParsedJobAndAliasesAreTodayKinds) {
  const Manifest* m = manifest();
  CAM_ASSERT(m != nullptr);
  for (const auto& c : m->faults) {
    if (c.id != "F07" && c.id != "F08") continue;
    auto base = loadSetup(&readWorkspaceFile, m->machine, c.job);
    auto edited = loadSetupForCase(&readWorkspaceFile, *m, c);
    CAM_ASSERT(base.ok() && edited.ok());
    if (c.id == "F07") {
      CAM_EXPECT_NEAR(edited.value().job.lengthOffsets.at(1).geometry, 950.0, 0.0);
      CAM_EXPECT_NEAR(base.value().job.lengthOffsets.at(1).geometry, 95.0, 0.0);
    } else {
      CAM_EXPECT_NEAR(edited.value().job.workOffsets.at(0).value.x, -850.0, 0.0);
      CAM_EXPECT_NEAR(base.value().job.workOffsets.at(0).value.x, -350.0, 0.0);
    }
  }
  for (const auto& [from, to] : kKindAliases) {
    CAM_EXPECT(std::find(kFutureKinds.begin(), kFutureKinds.end(), from) != kFutureKinds.end());
    CAM_EXPECT(std::find(kTodayKinds.begin(), kTodayKinds.end(), to) != kTodayKinds.end());
  }
}

CAM_TEST(HsimJson, ParsesAndRejects) {
  auto ok = parseJson(R"({"a": [1, -2.5e1, "x\"y", true, null], "b": {}})");
  CAM_ASSERT(ok.ok());
  const Json* a = ok.value().find("a");
  CAM_ASSERT(a != nullptr && a->isArray() && a->elements.size() == 5);
  CAM_EXPECT_NEAR(a->elements[1].number, -25.0, 0.0);
  CAM_EXPECT(a->elements[2].string == "x\"y");
  CAM_EXPECT(!parseJson(R"({"a": 1, "a": 2})").ok());   // duplicate key
  CAM_EXPECT(!parseJson(R"({"a": 1,})").ok());          // trailing comma
  CAM_EXPECT(!parseJson(R"({"a": 1} x)").ok());         // trailing text
  CAM_EXPECT(!parseJson(R"(["unterminated)").ok());
}
