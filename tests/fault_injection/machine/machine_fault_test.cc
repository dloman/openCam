// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
//
// V4 milestone 1 fault-injection test. Runs the machine simulation (FCL CollisionWorld) on the
// hsim set in tests/hsim/manifest.json with its V7 machine and job files (overrides applied):
// - each V4 target fault (F02 F03 F04 F05 F06 F07 F08 F12 F18) must be reported with the
//   expected kind on the expected line, with no error or cannot-verify issue on an earlier
//   program line (setup issues, line 0, may precede it);
// - every clean program must be "verified" with no issue except near-miss warnings, and every
//   interpreted motion simulated;
// - results are identical across two runs.
//
// Manifest kinds are the provisional hsim vocabulary; the mapping to V4 issues is explicit:
//   fixture_contact   kFixtureContact; "tool" in the bodies means any tool part
//   holder_contact    kHolderContact
//   shank_contact     kShankContact
//   spindle_contact   any contact issue with a spindle-link body ("spindle nose" =
//                     "spindle_nose"); V4 names it by what was hit (fixture_contact here)
//   axis_overtravel   kAxisOverTravel on the manifest's axis
//   spindle_off_feed  kSpindleOffFeed
#include <algorithm>
#include <chrono>
#include <cstdio>
#include <string>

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

std::string normal(std::string s) {
  std::replace(s.begin(), s.end(), ' ', '_');
  return s;
}

bool isTool(BodyRole r) { return r == BodyRole::kFlutes || r == BodyRole::kShank || r == BodyRole::kHolder; }

bool isContact(IssueKind k) {
  return k == IssueKind::kRapidIntoStock || k == IssueKind::kShankContact || k == IssueKind::kHolderContact ||
         k == IssueKind::kSpindleContact || k == IssueKind::kFixtureContact || k == IssueKind::kMachineContact;
}

// Does issue `is` satisfy the manifest expectation (kind mapping above, line, bodies, axis)?
bool satisfies(const Issue& is, const hsim::Expectation& e) {
  if (is.line != e.line) return false;
  if (e.kind == "spindle_contact") {
    if (!isContact(is.kind)) return false;
    if (std::find(is.roles.begin(), is.roles.end(), BodyRole::kSpindleBody) == is.roles.end()) return false;
  } else if (e.kind == "axis_overtravel") {
    if (is.kind != IssueKind::kAxisOverTravel || (!e.axis.empty() && is.axis != e.axis)) return false;
  } else if (issueKindName(is.kind) != e.kind) {
    return false;
  }
  // Bodies: each named body must be in the issue; "tool" matches any tool part.
  for (const auto& b : e.bodies) {
    bool found = false;
    for (std::size_t i = 0; i < is.bodies.size(); ++i) {
      if (b == "tool") found = found || (i < is.roles.size() && isTool(is.roles[i]));
      else found = found || normal(is.bodies[i]) == normal(b);
    }
    if (!found) return false;
  }
  return true;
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

const std::vector<std::string> kTargets = {"F02", "F03", "F04", "F05", "F06", "F07", "F08", "F12", "F18"};

}  // namespace

CAM_TEST(MachineFaultSet, TargetFaultsOnTheirLine) {
  const hsim::Manifest* m = manifest();
  CAM_ASSERT(m != nullptr);
  int ran = 0;
  for (const auto& c : m->faults) {
    if (std::find(kTargets.begin(), kTargets.end(), c.id) == kTargets.end()) continue;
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
    bool found = false;
    for (const auto& is : res.issues) found = found || satisfies(is, c.expect);
    bool early = false;
    for (const auto& is : res.issues)
      early = early || (is.line > 0 && is.line < c.expect.line && is.severity != Severity::kWarning);
    std::printf("%s %-24s expect %s line %d: %s\n%s", c.id.c_str(), c.fault.c_str(), c.expect.kind.c_str(),
                c.expect.line, found && !early ? "DETECTED" : "MISSED", describe(res).c_str());
    if (!found) fail(c.id + ": expected " + c.expect.kind + " on line " + std::to_string(c.expect.line));
    if (early) fail(c.id + ": an issue was reported before line " + std::to_string(c.expect.line));
    if (res.status == RunStatus::kVerified) fail(c.id + ": status verified on a faulty program");
    auto again = runCase(s.value(), c.programText);
    if (!again.ok() || !sameResult(res, again.value())) fail(c.id + ": second run differs");
  }
  CAM_EXPECT(ran == static_cast<int>(kTargets.size()));
}

CAM_TEST(MachineFaultSet, CleanSetVerified) {
  const hsim::Manifest* m = manifest();
  CAM_ASSERT(m != nullptr);
  CAM_EXPECT(!m->clean.empty());
  for (const auto& c : m->clean) {
    auto s = hsim::loadSetup(&readWorkspaceFile, m->machine, c.job);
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
    std::printf("%s %s (%.3f s): %s", c.id.c_str(), c.title.c_str(), secs, describe(res).c_str());
    if (res.status != RunStatus::kVerified) fail(c.id + ": not verified");
    for (const auto& is : res.issues)
      if (is.severity != Severity::kWarning) fail(c.id + ": line " + std::to_string(is.line) + ": " + is.message);
    if (res.simulatedMotions != res.interpretedMotions) fail(c.id + ": not every motion simulated");
    auto again = runCase(s.value(), c.programText);
    if (!again.ok() || !sameResult(res, again.value())) fail(c.id + ": second run differs");
  }
}

// Other cases, printed for the record. Those that need V4 must never pass silently: each is
// reported as some issue or "cannot verify" (not required to be line-exact). Faults owned by
// other cards (V6 arc-plane words, units) are interpretation errors the machine simulation
// cannot see: it simulates the motions the interpreter produced.
CAM_TEST(MachineFaultSet, OtherFaultsNeverVerified) {
  const hsim::Manifest* m = manifest();
  CAM_ASSERT(m != nullptr);
  for (const auto& c : m->faults) {
    if (std::find(kTargets.begin(), kTargets.end(), c.id) != kTargets.end()) continue;
    auto s = hsim::loadSetupForCase(&readWorkspaceFile, *m, c);
    if (!s.ok()) continue;
    auto r = runCase(s.value(), c.programText);
    if (!r.ok()) continue;   // a run error is not a pass either
    std::printf("%s %s (not a V4 target): %s", c.id.c_str(), c.fault.c_str(), describe(r.value()).c_str());
    const bool needsV4 = std::find(c.needs.begin(), c.needs.end(), "V4") != c.needs.end();
    if (needsV4 && r.value().status == RunStatus::kVerified)
      fail(c.id + ": a faulty program was verified (" + c.fault + ")");
  }
}
