// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
//
// Hand-written programs in the style of the shop's Fusion 360 Haas post ("SBHX HAAS (pre-NGC)",
// docs/hsim/fusion-sbhx-post.md), run through the product pipeline (runToday: V7 pre-run, V1/V6
// interpreter, V4 machine simulation with FCL) on the inch test machine with
// g53_ignores_length_offset true (fixtures/hsim/fusion). The programs are test data written for
// these tests, not output of the post, and unverified on a machine.
//   - Clean programs verify with no blocking finding, with the block delete switch on (the
//     tool check at the start skipped) and off (each tool loaded, M0 after each), twice each
//     with identical findings.
//   - Programs with codes hsim does not model are refused on the line of that code.
//   - On the machine file without the G53 key the first G53 Z with G43 active is refused.
//   - With block delete "either" both positions are checked in one runToday; a finding names the
//     position it occurs in.
#include <cstdio>
#include <string>
#include <vector>

#include "engine/sim/interp/gcode_interpreter.h"
#include "engine/sim/setup/prerun_check.h"
#include "engine/testing/cam_test.h"
#include "engine/testing/data_file.h"
#include "tests/hsim/fault_set.h"

using namespace cam;
using namespace cam::hsim;

namespace {

std::string readWorkspaceFile(const std::string& path) { return ::cam::testing::readDataFile(path); }

void fail(const std::string& message) { ::cam::testing::reportFailure(__FILE__, __LINE__, message); }

const std::string kDir = "fixtures/hsim/fusion/";
const std::string kMachine = kDir + "test_vmc_inch_g53.machine.json";
const std::string kJob = kDir + "vise_fusion.job.json";

std::string program(const std::string& name) {
  const std::string text = readWorkspaceFile(kDir + name);
  if (text.empty()) fail("cannot read " + kDir + name);
  return text;
}

// 1-based line of the n-th line (1 = first) containing `part`, comment-only lines skipped; 0 if none.
int lineOf(const std::string& text, const std::string& part, int n = 1) {
  int line = 1;
  std::size_t start = 0;
  while (start <= text.size()) {
    std::size_t end = text.find('\n', start);
    if (end == std::string::npos) end = text.size();
    const std::string l = text.substr(start, end - start);
    if (!l.empty() && l[0] != '(' && l.find(part) != std::string::npos && --n == 0) return line;
    if (end == text.size()) break;
    start = end + 1;
    ++line;
  }
  return 0;
}

void expectClean(const std::string& name, bool blockDelete) {
  auto setup = loadSetup(&readWorkspaceFile, kMachine, kJob);
  if (!setup.ok()) return fail(name + ": " + setup.error().message);
  setup.value().machine.profile.blockDelete = blockDelete;
  settingsFromClassicView(setup.value().machine);
  const std::string text = program(name);
  const std::vector<Finding> f = runToday(text, setup.value());
  std::printf("  %s block delete %s: %s\n", name.c_str(), blockDelete ? "on " : "off",
              f.empty() ? "verified, no findings" : describe(f).c_str());
  if (hasBlocking(f)) fail(name + " (block delete " + (blockDelete ? "on" : "off") + "): " + describe(f));
  if (runToday(text, setup.value()) != f) fail(name + ": findings differ between two runs");
}

}  // namespace

CAM_TEST(FusionPostPrograms, CleanProgramsVerifyWithBlockDeleteOnAndOff) {
  for (const char* name : {"fusion_01_pocket_drill_tap.nc", "fusion_02_face_bore_peck_tap.nc",
                           "fusion_03_g28_retract_g0_rapids.nc"}) {
    expectClean(name, true);
    expectClean(name, false);
  }
}

// The block delete switch decides whether the tool check at the start runs: with it off every
// tool is loaded once (T M6, M0); DPRNT lines are notes either way and move nothing.
CAM_TEST(FusionPostPrograms, BlockDeleteSwitchRunsTheToolCheck) {
  auto setup = loadSetup(&readWorkspaceFile, kMachine, kJob);
  CAM_ASSERT(setup.ok());
  const std::string text = program("fusion_01_pocket_drill_tap.nc");
  auto count = [&](bool blockDelete, sim::EventKind kind, const std::string& noteText = "") {
    auto s = setup.value();
    s.machine.profile.blockDelete = blockDelete;
    s.machine.profile.blockDeleteEither = false;
    settingsFromClassicView(s.machine);
    auto inputs = sim::setup::buildSimulationInputs(s, {});
    if (!inputs.ok()) return -1;
    auto r = sim::interpret(text, inputs.value().options);
    if (!r.ok()) return -1;
    int n = 0;
    for (const auto& e : r.value().events)
      n += e.kind == kind && (noteText.empty() || e.text.find(noteText) != std::string::npos) ? 1 : 0;
    return n;
  };
  CAM_EXPECT(count(true, sim::EventKind::kToolChange) == 4);
  CAM_EXPECT(count(false, sim::EventKind::kToolChange) == 8);
  CAM_EXPECT(count(true, sim::EventKind::kProgramStop) == 0);
  CAM_EXPECT(count(false, sim::EventKind::kProgramStop) == 5);
  CAM_EXPECT(count(true, sim::EventKind::kOptionalStop) == 3);
  CAM_EXPECT(count(true, sim::EventKind::kNote, "DPRNT") == 13);
  CAM_EXPECT(count(false, sim::EventKind::kNote, "DPRNT") == 13);  // DPRNT lines are not block-deleted
}

// Without g53_ignores_length_offset (the shop's file today) the first "G53 G0 Z0." made with G43
// active (the retract after the first tool) is "cannot verify" on its line.
CAM_TEST(FusionPostPrograms, G53WithLengthCompNeedsTheMachineKey) {
  auto setup = loadSetup(&readWorkspaceFile, "tests/hsim/machines/test_vmc_inch.machine.json", kJob);
  CAM_ASSERT(setup.ok());
  CAM_EXPECT(setup.value().machine.profile.g53IgnoresLengthOffset == sim::setup::YesNoSetting::kUnset);
  const std::string text = program("fusion_01_pocket_drill_tap.nc");
  const int line = lineOf(text, "G53 G0 Z0.", 2);
  CAM_ASSERT(line > 0);
  const auto f = runToday(text, setup.value());
  Expectation e;
  e.kind = "cannot_verify";
  e.line = line;
  e.messageContains = "g53_ignores_length_offset";
  if (!matches(f, e)) fail("expected cannot_verify on line " + std::to_string(line) + ", got: " + describe(f));
  for (const Finding& x : f)
    if (!x.warning && x.line > 0 && x.line < line) fail("blocking finding before the G53 line: " + describe(f));
}

namespace {

struct Refused {
  const char* program;
  const char* lineText;        // the refused block (first line containing it)
  const char* kind;
  const char* messageContains;
  bool g154Software = true;    // test machine: G154 selects work offsets; false: as on 9.24F
};

}  // namespace

// Codes the post writes for operations or options hsim does not model: refused on their line,
// nothing blocking before it, and a fault on the same skeleton is found (the programs do run).
CAM_TEST(FusionPostPrograms, UnmodelledCodesAreRefusedOnTheirLine) {
  const std::vector<Refused> cases = {
      {"fusion_r01_probe_g65.nc", "G65 P9832", "program_error", "G65 macro call"},
      {"fusion_r02_manual_nc_message.nc", "#3006=1", "program_error", "#3006 stop message"},
      {"fusion_r03_work_offset_g154.nc", "G154 P1", "cannot_verify", "five-axis tapping cycle", false},
      {"fusion_r04_engrave_g47.nc", "G47 E10.", "program_error", "G47 engraving"},
      {"fusion_r05_parametric_feed.nc", "#100=40.", "program_error", "parametric feeds"},
      {"fusion_r06_g95_tapping.nc", "G95", "program_error", "G95"},
      {"fusion_f01_drill_into_vise_base.nc", "G83 X2. Y1.25 Z-1.3", "fixture_contact", ""},
  };
  for (const Refused& c : cases) {
    auto setup = loadSetup(&readWorkspaceFile, kMachine, kJob);
    if (!setup.ok()) { fail(std::string(c.program) + ": " + setup.error().message); continue; }
    if (!c.g154Software) setup.value().machine.profile.g154SelectsWorkOffset = sim::setup::YesNoSetting::kNo;
    settingsFromClassicView(setup.value().machine);
    const std::string text = program(c.program);
    const int line = lineOf(text, c.lineText);
    if (line == 0) { fail(std::string(c.program) + ": no line with " + c.lineText); continue; }
    const auto f = runToday(text, setup.value());
    std::printf("  %s: %s\n", c.program, describe(f).c_str());
    Expectation e;
    e.kind = c.kind;
    e.line = line;
    e.messageContains = c.messageContains;
    if (std::string(c.kind) == "fixture_contact") e.bodies = {"tool", "vise base"};
    if (!matches(f, e))
      fail(std::string(c.program) + ": expected " + c.kind + " on line " + std::to_string(line) + ", got: " + describe(f));
    for (const Finding& x : f)
      if (!x.warning && x.line > 0 && x.line < line)
        fail(std::string(c.program) + ": blocking finding before line " + std::to_string(line) + ": " + describe(f));
  }
}

// The post writes multi-axis rapids as G1 F300. (in/min). With the machine file's
// shop_rules.positioning_feed (7620 mm/min) such a move through stock is a rapid into stock on its
// line (V9 F36); without the key it is a cut and the program verifies (the gap the key closes).
// The same link at a cutting feed is a cut, and the clean programs (G1 F300. links above the
// stock) verify with the key set (CleanProgramsVerifyWithBlockDeleteOnAndOff).
CAM_TEST(FusionPostPrograms, PositioningFeedLinkThroughStockIsFound) {
  const std::string text = readWorkspaceFile("tests/hsim/faults/f36_fusion_positioning_feed_into_stock.nc");
  CAM_ASSERT(!text.empty());
  const std::string link = "G1 X3. Y1.75 Z-0.1 F300.";
  const int line = lineOf(text, link);
  CAM_ASSERT(line > 0);
  auto setup = loadSetup(&readWorkspaceFile, kMachine, kJob);
  CAM_ASSERT(setup.ok());
  CAM_EXPECT(setup.value().machine.shopRules.positioningFeed == 7620.0);
  const auto f = runToday(text, setup.value());
  std::printf("  f36 positioning feed set: %s\n", describe(f).c_str());
  Expectation e;
  e.kind = "rapid_into_stock";
  e.line = line;
  e.messageContains = "positioning feed";
  e.bodies = {"flutes", "stock"};
  if (!matches(f, e)) fail("expected rapid_into_stock on line " + std::to_string(line) + ", got: " + describe(f));
  for (const Finding& x : f)
    if (!x.warning && x.line > 0 && x.line < line) fail("blocking finding before the link: " + describe(f));

  auto unset = setup.value();
  unset.machine.shopRules.positioningFeed.reset();
  const auto u = runToday(text, unset);
  std::printf("  f36 positioning feed unset: %s\n", u.empty() ? "verified, no findings" : describe(u).c_str());
  CAM_EXPECT(!hasBlocking(u));

  std::string cut = text;
  cut.replace(cut.find(link), link.size(), "G1 X3. Y1.75 Z-0.1 F60.");
  const auto c = runToday(cut, setup.value());
  std::printf("  f36 link at F60.: %s\n", c.empty() ? "verified, no findings" : describe(c).c_str());
  CAM_EXPECT(!hasBlocking(c));
}

namespace {

// The program with the one occurrence of `from` replaced (empty if not exactly one).
std::string replaced(std::string text, const std::string& from, const std::string& to) {
  const auto at = text.find(from);
  if (at == std::string::npos || text.find(from, at + 1) != std::string::npos) return "";
  return text.replace(at, from.size(), to);
}

bool blockingIn(const std::vector<Finding>& f, const std::string& position) {
  for (const Finding& x : f)
    if (!x.warning && (x.blockDelete == position || x.blockDelete == "both")) return true;
  return false;
}

}  // namespace

// block_delete "either" (the shop's answer: the machinist runs the switch on and off): the clean
// programs (each has the block-deleted tool check) verify in both positions; a "/" line that is
// dangerous only with the switch OFF, or a needed retract behind "/" (dangerous only with it ON),
// is found in that position only; a program without "/" lines runs once ("both").
CAM_TEST(FusionPostPrograms, BlockDeleteEitherChecksBothPositions) {
  auto setup = loadSetup(&readWorkspaceFile, kMachine, kJob);
  CAM_ASSERT(setup.ok());
  sim::setup::Setup either = setup.value();
  either.machine.profile.blockDeleteEither = true;
  settingsFromClassicView(either.machine);
  for (const char* name : {"fusion_01_pocket_drill_tap.nc", "fusion_02_face_bore_peck_tap.nc",
                           "fusion_03_g28_retract_g0_rapids.nc"}) {
    const std::string text = program(name);
    const std::vector<Finding> f = runToday(text, either);
    std::printf("  %s block delete either: %s\n", name, f.empty() ? "verified, no findings" : describe(f).c_str());
    if (hasBlocking(f)) fail(std::string(name) + " (block delete either): " + describe(f));
    for (const Finding& x : f)
      if (x.blockDelete.empty()) fail(std::string(name) + ": finding without a block delete position");
    if (runToday(text, either) != f) fail(std::string(name) + ": findings differ between two runs");
  }

  const std::string base = program("fusion_01_pocket_drill_tap.nc");
  // OFF only: a block-deleted rapid down into the stock over the pocket.
  const std::string plunge = replaced(base, "N195 G0 Z0.2\n", "N195 G0 Z0.2\n/ N196 G0 Z-0.2\n");
  CAM_ASSERT(!plunge.empty());
  const int plungeLine = lineOf(plunge, "N196 G0 Z-0.2");
  const auto p = runToday(plunge, either);
  std::printf("  plunge behind '/': %s\n", describe(p).c_str());
  CAM_EXPECT(hasBlocking(p) && blockingIn(p, "off") && !blockingIn(p, "on"));
  bool onLine = false;
  for (const Finding& x : p) onLine = onLine || (!x.warning && x.line == plungeLine && x.blockDelete == "off");
  if (!onLine) fail("expected a blocking finding with block delete off on line " + std::to_string(plungeLine) + ": " + describe(p));
  auto fixedOn = setup.value();
  fixedOn.machine.profile.blockDelete = true;
  settingsFromClassicView(fixedOn.machine);
  CAM_EXPECT(!hasBlocking(runToday(plunge, fixedOn)));  // one position (ON) would miss it

  // ON only: the retract after the pocket is block-deleted; the next positioning move (G1 F300.,
  // checked as a rapid) then runs through the stock at the pocket depth.
  const std::string skipped =
      replaced(base, "N305 G0 Z0.6\nN310 M5\n", "/ N305 G0 Z0.6\nN307 G1 X0.5 Y0.5 F300.\nN310 M5\n");
  CAM_ASSERT(!skipped.empty());
  const int linkLine = lineOf(skipped, "N307 G1 X0.5 Y0.5 F300.");
  const auto s = runToday(skipped, either);
  std::printf("  retract behind '/': %s\n", describe(s).c_str());
  CAM_EXPECT(hasBlocking(s) && blockingIn(s, "on") && !blockingIn(s, "off"));
  bool linkFound = false;
  for (const Finding& x : s) linkFound = linkFound || (!x.warning && x.line == linkLine && x.blockDelete == "on");
  if (!linkFound) fail("expected a blocking finding with block delete on on line " + std::to_string(linkLine) + ": " + describe(s));

  // No "/" line: one run, every finding "both".
  std::string noSlash;
  for (std::size_t start = 0; start < base.size();) {
    std::size_t end = base.find('\n', start);
    if (end == std::string::npos) end = base.size();
    const std::string l = base.substr(start, end - start);
    if (l.rfind("/", 0) != 0) noSlash += l + "\n";
    start = end + 1;
  }
  const std::string bad = replaced(noSlash, "N195 G0 Z0.2\n", "N195 G0 Z-0.2\n");
  CAM_ASSERT(!bad.empty());
  const auto b = runToday(bad, either);
  CAM_EXPECT(hasBlocking(b));
  for (const Finding& x : b) CAM_EXPECT(x.blockDelete == "both");
}
