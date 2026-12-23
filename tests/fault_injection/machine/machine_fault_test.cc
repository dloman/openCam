// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
//
// V4 fault-injection test through the product entry point runProgramOnMachine (FCL
// CollisionWorld) on the hsim set in tests/hsim/manifest.json, with its V7 machine and job files
// (per-case machine and overrides through loadSetupForCase). The manifest is the one source of
// truth: which cases V4 must detect, which clean cases must verify, and which are pending, all
// come from it (`detectedBy`, `needs`, available()). The V9 runner (//tests/hsim:fault_set_test)
// checks every case's kind and line through the same pipeline composed with the pre-run and
// interpreter kinds kept; this test checks what only the V4 result shows:
// - every available fault with detectedBy V4 is reported by runProgramOnMachine with the
//   expected kind on the expected line (hsim::machineFindings + hsim::matches: bodies, axis,
//   spindle_contact as any contact with a spindle-link body), with no blocking issue on an
//   earlier program line (setup issues, line 0, may precede it);
// - no fault case, available or pending, ever comes back "verified";
// - every available clean case is "verified" with no issue except warnings, and every
//   interpreted motion simulated; every pending clean case is not verified and still has a
//   blocking issue on its `today` line;
// - the verdict and the lines of blocking issues agree with the V9 runner's (hsim::runToday),
//   so the runner cannot drift from the product entry point;
// - clean results are identical across two runs (the runner checks every case twice).
#include <algorithm>
#include <chrono>
#include <cstdio>
#include <string>
#include <vector>

#include "engine/adapters/fcl/fcl_collision_world.h"
#include "engine/sim/machine/machine_sim.h"
#include "engine/testing/cam_test.h"
#include "engine/testing/data_file.h"
#include "tests/hsim/fault_set.h"

using namespace cam;
using namespace cam::sim::machine;

namespace {

std::string readWorkspaceFile(const std::string& path) { return ::cam::testing::readDataFile(path); }
void fail(const std::string& message) { ::cam::testing::reportFailure(__FILE__, __LINE__, message); }

const hsim::Manifest* manifest() {
  static const Result<hsim::Manifest> m = hsim::loadManifest(&readWorkspaceFile);
  if (!m.ok()) {
    fail("manifest: " + m.error().message);
    return nullptr;
  }
  return &m.value();
}

CollisionWorldFactory fcl() {
  return [] { return adapters::makeFclCollisionWorld(); };
}

Result<MachineSimResult> runCase(const sim::setup::Setup& s, const std::string& text) {
  return runProgramOnMachine(s, text, "", {}, fcl());
}

std::string describe(const MachineSimResult& r) {
  std::string s = std::string(runStatusName(r.status)) + ", " + std::to_string(r.simulatedMotions) + "/" +
                  std::to_string(r.interpretedMotions) + " motions\n";
  for (const auto& is : r.issues)
    s += std::string("    line ") + std::to_string(is.line) + " " + issueKindName(is.kind) + " [" +
         severityName(is.severity) + "] " + is.message + "\n";
  return s;
}

bool sameResult(const MachineSimResult& a, const MachineSimResult& b) {
  if (a.status != b.status || a.issues.size() != b.issues.size() || a.assumptions != b.assumptions ||
      a.simulatedMotions != b.simulatedMotions)
    return false;
  for (std::size_t i = 0; i < a.issues.size(); ++i) {
    const Issue &x = a.issues[i], &y = b.issues[i];
    if (x.kind != y.kind || x.line != y.line || x.message != y.message || x.distance != y.distance) return false;
  }
  return true;
}

std::vector<int> blockingLines(const std::vector<hsim::Finding>& findings) {
  std::vector<int> out;
  for (const auto& f : findings)
    if (!f.warning) out.push_back(f.line);
  std::sort(out.begin(), out.end());
  return out;
}

bool hasBlockingOn(const MachineSimResult& r, int line) {
  return std::any_of(r.issues.begin(), r.issues.end(),
                     [&](const Issue& is) { return is.severity != Severity::kWarning && is.line == line; });
}

// runProgramOnMachine and the V9 runner must agree: verified exactly when the runner reports no
// blocking finding, and blocking issues on the same lines.
void crossCheck(const std::string& id, const sim::setup::Setup& s, const std::string& text,
                const MachineSimResult& product) {
  const auto runner = hsim::runToday(text, s);
  const bool productVerified = product.status == RunStatus::kVerified;
  if (productVerified == hsim::hasBlocking(runner))
    fail(id + ": runProgramOnMachine says " + runStatusName(product.status) + " but the V9 runner reports: " +
         hsim::describe(runner));
  if (blockingLines(hsim::machineFindings(product)) != blockingLines(runner))
    fail(id + ": blocking issue lines differ between runProgramOnMachine and the V9 runner (" +
         hsim::describe(runner) + ")");
}

}  // namespace

CAM_TEST(MachineFaultSet, V4FaultsOnTheirLine) {
  const hsim::Manifest* m = manifest();
  CAM_ASSERT(m != nullptr);
  int ran = 0;
  for (const auto& c : m->faults) {
    if (!c.available() || c.detectedBy != "V4") continue;
    ++ran;
    auto s = hsim::loadSetupForCase(&readWorkspaceFile, *m, c);
    if (!s.ok()) {
      fail(c.id + ": setup: " + s.error().message);
      continue;
    }
    auto r = runCase(s.value(), c.programText);
    if (!r.ok()) {
      fail(c.id + ": run: " + r.error().message);
      continue;
    }
    const MachineSimResult& res = r.value();
    const auto findings = hsim::machineFindings(res);
    const bool found = hsim::matches(findings, c.expect);
    bool early = false;
    for (const auto& is : res.issues)
      early = early || (is.line > 0 && is.line < c.expect.line && is.severity != Severity::kWarning);
    std::printf("%s %-26s expect %s line %d: %s\n%s", c.id.c_str(), c.fault.c_str(), c.expect.kind.c_str(),
                c.expect.line, found && !early ? "DETECTED" : "MISSED", describe(res).c_str());
    if (!found) fail(c.id + ": expected " + c.expect.kind + " on line " + std::to_string(c.expect.line));
    if (early) fail(c.id + ": an issue was reported before line " + std::to_string(c.expect.line));
    if (res.status == RunStatus::kVerified) fail(c.id + ": status verified on a faulty program");
    crossCheck(c.id, s.value(), c.programText, res);
  }
  std::printf("V4-detected fault cases run: %d\n", ran);
  CAM_EXPECT(ran >= 9);  // F02 F03 F05 F06 F07 F08 F12 F18 at least, plus what moved to V4 since
}

CAM_TEST(MachineFaultSet, CleanSetVerified) {
  const hsim::Manifest* m = manifest();
  CAM_ASSERT(m != nullptr);
  int verified = 0, pending = 0;
  for (const hsim::CleanCase* cp : m->allClean()) {
    const hsim::CleanCase& c = *cp;
    auto s = hsim::loadSetupForCase(&readWorkspaceFile, *m, c);
    if (!s.ok()) {
      fail(c.id + ": setup: " + s.error().message);
      continue;
    }
    const auto t0 = std::chrono::steady_clock::now();
    auto r = runCase(s.value(), c.programText);
    const double secs = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
    if (!r.ok()) {
      fail(c.id + ": run: " + r.error().message);
      continue;
    }
    const MachineSimResult& res = r.value();
    // Wall time is printed for the record only; it never enters a result.
    std::printf("%s %s%s (%.3f s): %s", c.id.c_str(), c.title.c_str(), c.available() ? "" : " [PENDING]", secs,
                describe(res).c_str());
    if (!c.available()) {
      // Pending: must not verify, and must still stop on its stated line.
      ++pending;
      if (res.status == RunStatus::kVerified) fail(c.id + ": pending clean case verified; move its needs");
      if (c.today && !hasBlockingOn(res, c.today->line))
        fail(c.id + ": no blocking issue on its today line " + std::to_string(c.today->line));
    } else {
      ++verified;
      if (res.status != RunStatus::kVerified) fail(c.id + ": not verified");
      for (const auto& is : res.issues)
        if (is.severity != Severity::kWarning) fail(c.id + ": line " + std::to_string(is.line) + ": " + is.message);
      if (res.simulatedMotions != res.interpretedMotions) fail(c.id + ": not every motion simulated");
      auto again = runCase(s.value(), c.programText);
      if (!again.ok() || !sameResult(res, again.value())) fail(c.id + ": second run differs");
    }
    crossCheck(c.id, s.value(), c.programText, res);
  }
  std::printf("clean cases: %d verified, %d pending\n", verified, pending);
  CAM_EXPECT(verified > 0);
}

// Faults not detected by V4 (pre-run, interpreter, pending): printed for the record. None may come
// back "verified"; pending ones must still stop on their `today` line.
CAM_TEST(MachineFaultSet, OtherFaultsNeverVerified) {
  const hsim::Manifest* m = manifest();
  CAM_ASSERT(m != nullptr);
  for (const auto& c : m->faults) {
    if (c.available() && c.detectedBy == "V4") continue;
    auto s = hsim::loadSetupForCase(&readWorkspaceFile, *m, c);
    if (!s.ok()) {
      fail(c.id + ": setup: " + s.error().message);
      continue;
    }
    auto r = runCase(s.value(), c.programText);
    if (!r.ok()) {
      fail(c.id + ": run: " + r.error().message);
      continue;
    }
    const MachineSimResult& res = r.value();
    std::printf("%s %s (detected by %s%s): %s", c.id.c_str(), c.fault.c_str(), c.detectedBy.c_str(),
                c.available() ? "" : ", PENDING", describe(res).c_str());
    if (res.status == RunStatus::kVerified) fail(c.id + ": a faulty program was verified (" + c.fault + ")");
    if (!c.available() && c.today && !hasBlockingOn(res, c.today->line))
      fail(c.id + ": pending fault has no blocking issue on its today line " + std::to_string(c.today->line));
    crossCheck(c.id, s.value(), c.programText, res);
  }
}
