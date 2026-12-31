// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
//
// hsim release-gate runner (task V9). Loads tests/hsim/manifest.json (with the V7 machine and job
// files it names), runs every case through the product pipeline (V7 pre-run, V1/V6 interpreter,
// V4 machine simulation with FCL; runToday in fault_set.h) and:
// - checks the manifest covers every fault class V9 names and every case is well formed;
// - fails unless every *available* fault case (all cards in `needs` are linked here) reports the
//   expected issue on the expected line, with no blocking finding on an earlier program line;
// - lists every pending case as "PENDING (needs ...)" with what the pipeline says, and fails if a
//   pending case reports nothing blocking or no longer reports its `today` issue (fail closed);
// - fails if any available clean program reports a blocking finding (warnings are allowed and
//   printed), or a pending clean program stops failing closed;
// - checks that results are identical when run twice.
// A pending case never counts as a pass: the V9 gate needs zero pending cases.
// Each case runs twice in total (cached), so the V4 runs are not repeated per test.
#include <algorithm>
#include <cstdio>
#include <map>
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

struct CaseRun {
  bool setupOk = false;
  std::string setupError;
  std::vector<Finding> findings;
  bool deterministic = true;
};

// Runs a case twice (determinism) and caches the first result, keyed by id.
template <typename Case>
const CaseRun& runCase(const Manifest& m, const Case& c) {
  static std::map<std::string, CaseRun> cache;
  auto it = cache.find(c.id);
  if (it != cache.end()) return it->second;
  CaseRun r;
  auto setup = loadSetupForCase(&readWorkspaceFile, m, c);
  if (!setup.ok()) {
    r.setupError = setup.error().message;
  } else {
    r.setupOk = true;
    r.findings = runToday(c.programText, setup.value());
    r.deterministic = runToday(c.programText, setup.value()) == r.findings;
  }
  return cache.emplace(c.id, std::move(r)).first->second;
}

// First blocking finding on a program line before `line` (setup issues, line 0, may precede).
const Finding* earlierBlocking(const std::vector<Finding>& findings, int line) {
  for (const Finding& f : findings)
    if (!f.warning && f.line > 0 && f.line < line) return &f;
  return nullptr;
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
      "peck_past_hole_bottom",  "subprogram_not_found",     "unknown_code",
      // Added 2026-12-21 (table tool setter, inch control, Haas cycles, offset codes).
      "wrong_h_table_setter",   "h_register_mistyped",      "setter_height_forgotten", "g21_on_inch_control",
      "inch_job_entered_as_mm", "bolt_circle_into_clamp",   "circular_pocket_into_jaw", "boring_shift_into_wall",
      "g83_r_below_top",        "feed_after_m06_without_m03", "g53_z_too_low",         "g10_wrong_work_offset",
      "g52_local_shift",        "g92_shift",
      // Added 2026-12-22 (the shop's Fusion post writes multi-axis rapids as G1 F300.).
      "positioning_feed_into_stock",
      // Added 2026-12-22 (the VF-3's umbrella tool changer over a tall fixture or part).
      "tool_changer_contact"};
  for (const auto& r : required) {
    bool found = false;
    for (const auto& c : m->faults) found = found || c.fault == r;
    if (!found) fail("no fault case for '" + r + "'");
  }
  CAM_EXPECT(m->allClean().size() >= 16);
}

CAM_TEST(HsimFaultSet, EverySetupLoads) {
  const Manifest* m = manifest();
  CAM_ASSERT(m != nullptr);
  for (const auto& c : m->faults) {
    auto s = loadSetupForCase(&readWorkspaceFile, *m, c);
    if (!s.ok()) fail(c.id + ": " + s.error().message);
  }
  for (const CleanCase* c : m->allClean()) {
    auto s = loadSetupForCase(&readWorkspaceFile, *m, *c);
    if (!s.ok()) fail(c->id + ": " + s.error().message);
  }
}

CAM_TEST(HsimFaultSet, AvailableFaultsAreDetectedOnTheirLine) {
  const Manifest* m = manifest();
  CAM_ASSERT(m != nullptr);
  int detected = 0, available = 0;
  for (const auto& c : m->faults) {
    if (!c.available()) continue;
    ++available;
    const CaseRun& r = runCase(*m, c);
    if (!r.setupOk) { fail(c.id + ": " + r.setupError); continue; }
    const auto& findings = r.findings;
    const Finding* early = earlierBlocking(findings, c.expect.line);
    if (matches(findings, c.expect) && !early) {
      ++detected;
      std::printf("  DETECTED %s %-44s %s at line %d (by %s)\n", c.id.c_str(), c.title.c_str(), c.expect.kind.c_str(),
                  c.expect.line, c.detectedBy.c_str());
    } else {
      std::printf("  MISSED   %s %-44s expected %s at line %d, got: %s\n", c.id.c_str(), c.title.c_str(),
                  c.expect.kind.c_str(), c.expect.line, describe(findings).c_str());
      if (early)
        fail(c.id + " (" + c.title + "): " + early->kind + " at line " + std::to_string(early->line) +
             " comes before the expected line " + std::to_string(c.expect.line));
      else
        fail(c.id + " (" + c.title + ") not detected: expected " + c.expect.kind + " at line " +
             std::to_string(c.expect.line) + ", got: " + describe(findings));
    }
  }
  std::printf("  available fault cases: %d of %zu, detected %d\n", available, m->faults.size(), detected);
  CAM_EXPECT(available > 0);
}

CAM_TEST(HsimFaultSet, PendingFaultsAreListedAndStillFailClosed) {
  const Manifest* m = manifest();
  CAM_ASSERT(m != nullptr);
  int pending = 0;
  for (const auto& c : m->faults) {
    if (c.available()) continue;
    ++pending;
    const CaseRun& r = runCase(*m, c);
    if (!r.setupOk) { fail(c.id + ": " + r.setupError); continue; }
    const auto& findings = r.findings;
    const std::string today = hasBlocking(findings) ? "today: " + describe(findings)
                                                    : "today: NO BLOCKING ISSUE (silent pass): " + describe(findings);
    std::printf("  PENDING  %s %-44s needs %s; wants %s at line %d; %s\n", c.id.c_str(), c.title.c_str(),
                join(c.missingCards()).c_str(), c.expect.kind.c_str(), c.expect.line, today.c_str());
    // Decision 0009 rule 1: a fault the pipeline cannot detect yet must still stop it.
    if (!hasBlocking(findings))
      fail(c.id + ": pending fault passes silently (" + c.fault + "); it must fail closed until " +
           join(c.missingCards()) + " lands");
    if (c.today && !matches(findings, *c.today))
      fail(c.id + ": the pipeline no longer reports " + c.today->kind + " at line " + std::to_string(c.today->line) +
           " (got: " + describe(findings) + "). It must fail closed until " + join(c.missingCards()) + " lands.");
  }
  std::printf("  pending fault cases: %d (each fails closed at its `today` line)\n", pending);
}

CAM_TEST(HsimFaultSet, CleanProgramsReportNoIssues) {
  const Manifest* m = manifest();
  CAM_ASSERT(m != nullptr);
  int verified = 0, pending = 0;
  for (const CleanCase* cp : m->allClean()) {
    const CleanCase& c = *cp;
    const CaseRun& r = runCase(*m, c);
    if (!r.setupOk) { fail(c.id + ": " + r.setupError); continue; }
    const auto& findings = r.findings;
    if (!c.available()) {
      // Pending clean case: it cannot be verified today. It never counts as a pass, and it must
      // keep failing closed with its `today` issue.
      ++pending;
      std::printf("  PENDING  %s %-44s needs %s; today: %s\n", c.id.c_str(), c.title.c_str(),
                  join(c.missingCards()).c_str(), describe(findings).c_str());
      if (!hasBlocking(findings))
        fail(c.id + ": pending clean case reports no blocking issue today; it must fail closed until " +
             join(c.missingCards()) + " lands, or move its needs");
      if (c.today && !matches(findings, *c.today))
        fail(c.id + ": the pipeline no longer reports " + c.today->kind + " at line " +
             std::to_string(c.today->line) + " (got: " + describe(findings) + ")");
      continue;
    }
    ++verified;
    std::printf("  CLEAN    %s %-44s %s\n", c.id.c_str(), c.title.c_str(), describe(findings).c_str());
    if (hasBlocking(findings)) fail(c.id + " (" + c.title + ") is clean but reported: " + describe(findings));
  }
  std::printf("  clean cases: %d verified (warnings only), %d pending (cannot verify today)\n", verified, pending);
}

CAM_TEST(HsimFaultSet, ResultsAreDeterministic) {
  const Manifest* m = manifest();
  CAM_ASSERT(m != nullptr);
  for (const auto& c : m->faults)
    if (!runCase(*m, c).deterministic) fail(c.id + ": findings differ between two runs");
  for (const CleanCase* c : m->allClean())
    if (!runCase(*m, *c).deterministic) fail(c->id + ": findings differ between two runs");
}

CAM_TEST(HsimFaultSet, MatchingUsesBodiesAxisAndSpindleRole) {
  Finding jaw{"fixture_contact", 15, "", false, {"spindle_nose", "fixed jaw"}, {"spindle_body", "fixture"}, ""};
  Expectation spindle{"spindle_contact", 15, "", "", {"spindle nose", "fixed jaw"}, ""};
  CAM_EXPECT(matches({jaw}, spindle));
  Expectation tool{"fixture_contact", 15, "", "", {"tool", "fixed jaw"}, ""};
  CAM_EXPECT(!matches({jaw}, tool));   // the spindle nose is not a tool part
  Finding flutes{"fixture_contact", 15, "", false, {"flutes", "fixed jaw"}, {"flutes", "fixture"}, ""};
  CAM_EXPECT(matches({flutes}, tool));
  CAM_EXPECT(!matches({flutes}, spindle));
  Finding nearMiss{"fixture_contact", 15, "", true, {"spindle_nose", "fixed jaw"}, {"spindle_body", "fixture"}, ""};
  CAM_EXPECT(!matches({nearMiss}, spindle));
  Finding overX{"axis_overtravel", 11, "", false, {}, {}, "X"};
  CAM_EXPECT(matches({overX}, Expectation{"axis_overtravel", 11, "", "", {}, "X"}));
  CAM_EXPECT(!matches({overX}, Expectation{"axis_overtravel", 11, "", "", {}, "Z"}));
  CAM_EXPECT(!matches({overX}, Expectation{"axis_overtravel", 12, "", "", {}, "X"}));
  CAM_EXPECT(hasBlocking({overX}) && !hasBlocking({nearMiss}));
}

CAM_TEST(HsimFaultSet, InterpreterRefusalsMapByKind) {
  using K = sim::RefusalKind;
  CAM_EXPECT(interpRefusalKind(K::kSubprogramNotFound, "") == "subprogram_not_found");
  CAM_EXPECT(interpRefusalKind(K::kArcPlaneWords, "") == "arc_plane_words");
  CAM_EXPECT(interpRefusalKind(K::kUnitsMismatch, "") == "units_mismatch");
  CAM_EXPECT(interpRefusalKind(K::kNotEnabled, "line 3: G53 machine-coordinate move") == "cannot_verify");
  CAM_EXPECT(interpRefusalKind(K::kNeedsMachineSetting, "") == "cannot_verify");
  CAM_EXPECT(interpRefusalKind(K::kUnknownPosition, "") == "cannot_verify");
  CAM_EXPECT(interpRefusalKind(K::kToolLengthNoH, "") == "missing_length_offset");
  CAM_EXPECT(interpRefusalKind(K::kCutterCompInterference, "") == "comp_interference");
  CAM_EXPECT(interpRefusalKind(K::kCannotVerify, "line 13: G43 without an H word (cannot verify)") ==
             "cannot_verify");  // the text is never read
  CAM_EXPECT(interpRefusalKind(K::kCannotVerify, "line 2: G04 with axis words") == "cannot_verify");
  CAM_EXPECT(interpRefusalKind(K::kControlAlarm, "") == "program_error");
  CAM_EXPECT(interpRefusalKind(K::kUnsupportedCode, "") == "program_error");
  CAM_EXPECT(interpRefusalKind(K::kCutterComp, "") == "program_error");
  // Message text alone never decides the kind: a units message under another kind is not units_mismatch.
  CAM_EXPECT(interpRefusalKind(K::kControlAlarm, "G20 (inch) on a control set up in mm") == "program_error");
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

// The machine-file keys the pending cases needed default to "unset" (the shop machine file's
// state): then the same programs must still fail closed, on the stated lines, with no contact or
// over-travel reported as found and nothing verified.
const Finding* firstBlocking(const std::vector<Finding>& findings) {
  for (const Finding& f : findings)
    if (!f.warning) return &f;
  return nullptr;
}

CAM_TEST(HsimFaultSet, UnsetMachineKeysFailClosed) {
  using sim::setup::ToolChangeXYSetting;
  using sim::setup::YesNoSetting;
  const Manifest* m = manifest();
  CAM_ASSERT(m != nullptr);
  struct Want {
    const char* id;
    bool unsetToolChange, unsetG28, unsetPocket;
    int line;
  };
  const Want wants[] = {
      {"F14", true, false, false, 21},   // X/Y unknown after M06 (G91 X20. Y20.)
      {"F14", false, true, false, 23},   // whether G28 cancelled G43 is unknown: Z after G28 unknown
      {"F27", false, false, true, 14},   // G13 path not confirmed
  };
  for (const Want& w : wants) {
    const FaultCase* c = nullptr;
    for (const auto& f : m->faults)
      if (f.id == w.id) c = &f;
    CAM_ASSERT(c != nullptr);
    auto s = loadSetupForCase(&readWorkspaceFile, *m, *c);
    CAM_ASSERT(s.ok());
    auto& p = s.value().machine.profile;
    if (w.unsetToolChange) p.toolChangeXY = ToolChangeXYSetting::kUnset;
    if (w.unsetG28) p.g28CancelsLengthOffset = YesNoSetting::kUnset;
    if (w.unsetPocket) p.circularPocketPath = sim::setup::CircularPocketPath::kUnset;
    settingsFromClassicView(s.value().machine);
    const auto findings = runToday(c->programText, s.value());
    const Finding* first = firstBlocking(findings);
    CAM_ASSERT(first != nullptr);
    CAM_EXPECT(first->kind == "cannot_verify");
    CAM_EXPECT(first->line == w.line);
    if (first->kind != "cannot_verify" || first->line != w.line)
      std::printf("%s: first blocking finding %s on line %d (%s)\n", w.id, first->kind.c_str(), first->line,
                  first->message.c_str());
  }
  for (const CleanCase* c : m->allClean()) {
    if (c->id != std::string("C09")) continue;
    auto s = loadSetupForCase(&readWorkspaceFile, *m, *c);
    CAM_ASSERT(s.ok());
    s.value().machine.profile.circularPocketPath = sim::setup::CircularPocketPath::kUnset;
    settingsFromClassicView(s.value().machine);
    const auto findings = runToday(c->programText, s.value());
    const Finding* first = firstBlocking(findings);
    CAM_ASSERT(first != nullptr);
    CAM_EXPECT(first->kind == "cannot_verify" && first->line == 13);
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

// Finding F: the web app (hsim_api.cc) turns an interpreter warning into "issues found"; runToday
// dropped them, so a clean case the product would not verify could pass the gate.
CAM_TEST(Adversarial, RunTodayDropsInterpreterWarnings) {
  auto s = loadSetup(&readWorkspaceFile, "fixtures/hsim/machines/test_vmc.machine.json",
                     "fixtures/hsim/jobs/vise_basic.job.json");
  CAM_ASSERT(s.ok());
  // No M30: hsim_api reports interpreter_warning "program has no M30/M2" -> "issues found"
  // (hsim_api_test MissingM30IsAWarning).
  const auto f = runToday("T1 M06\nG00 G90 G54 X150. Y30.\nG43 H01 Z25.\nM30\n", s.value());
  CAM_EXPECT(!hasBlocking(f));
  const auto g = runToday("T1 M06\nG00 G90 G54 X150. Y30.\nG43 H01 Z25.\n", s.value());
  CAM_EXPECT(hasBlocking(g));
  CAM_EXPECT(std::any_of(g.begin(), g.end(), [](const Finding& x) { return x.kind == "interpreter_warning"; }));
}
