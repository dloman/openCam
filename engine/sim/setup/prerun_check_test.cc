// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
// Pre-run validation (tasks/V7.md), the program scan it uses, and the simulation inputs built
// from a setup.
#include <string>
#include <vector>

#include "engine/sim/interp/gcode_interpreter.h"
#include "engine/sim/setup/prerun_check.h"
#include "engine/sim/setup/setup_test_data.h"
#include "engine/testing/cam_test.h"

using namespace cam;
using namespace cam::sim::setup;
using testdata::viseBasicSetup;

namespace {

// The program of tests/hsim/clean/c01 (outside contour, T1 with H1) plus a second tool.
const char* kClean = R"(%
O09101 (CLEAN)
(T99 IN A COMMENT IS NOT A TOOL CALL)
G90 G17 G40 G49 G80 G21
T1 M06
G00 G90 G54 X-15. Y-5. S8000 M03
G43 H01 Z25. M08
G01 Z-2. F300.
G41 D01 X0. Y0. F600.
G01 Y60.
G40 X-15. Y70.
G00 Z25.
T2 M06 ; spot drill
G43 H2 Z25.
G91 G28 Z0.
M30
%
)";

ProgramUsage scan(const std::string& text) { return scanProgramUsage(text, "O1", /*blockDelete=*/true); }

std::vector<Issue> check(const Setup& s, const std::string& program) { return prerunCheck(s, scan(program)); }

std::string describe(const std::vector<Issue>& issues) {
  std::string out;
  for (const Issue& i : issues)
    out += std::string("\n  ") + severityName(i.severity) + " " + issueKindName(i.kind) + " " + i.program + ":" +
           std::to_string(i.line) + " " + i.message;
  return out;
}

// Expects exactly one issue of `kind`, with the given severity and line.
void expectIssue(const std::vector<Issue>& issues, IssueKind kind, Severity severity, int line, int at) {
  int count = 0;
  for (const Issue& i : issues)
    if (i.kind == kind) {
      ++count;
      if (i.severity != severity || i.line != line)
        testing::reportFailure(__FILE__, at, std::string("wrong severity or line for ") + issueKindName(kind) + describe(issues));
    }
  if (count != 1)
    testing::reportFailure(__FILE__, at, std::string("expected one ") + issueKindName(kind) + ", got" + describe(issues));
}
#define EXPECT_ISSUE(issues, kind, severity, line) expectIssue((issues), (kind), (severity), (line), __LINE__)

void expectNoIssues(const std::vector<Issue>& issues, int at) {
  if (!issues.empty()) testing::reportFailure(__FILE__, at, "expected no issues, got" + describe(issues));
}
#define EXPECT_NO_ISSUES(issues) expectNoIssues((issues), __LINE__)

}  // namespace

// --- scan ------------------------------------------------------------------------------------------

CAM_TEST(ProgramScan, ToolsOffsetsAndWorkOffsets) {
  const ProgramUsage u = scan(kClean);
  CAM_EXPECT(u.problems.empty());
  CAM_ASSERT(u.toolCalls.size() == 2);
  CAM_EXPECT(u.toolCalls[0].value == 1 && u.toolCalls[0].line == 5 && u.toolCalls[0].activeTool == 0);
  CAM_EXPECT(u.toolCalls[1].value == 2 && u.toolCalls[1].line == 13 && u.toolCalls[1].activeTool == 1);
  CAM_ASSERT(u.lengthOffsets.size() == 2);
  CAM_EXPECT(u.lengthOffsets[0].value == 1 && u.lengthOffsets[0].activeTool == 1 && u.lengthOffsets[0].line == 7);
  CAM_EXPECT(u.lengthOffsets[1].value == 2 && u.lengthOffsets[1].activeTool == 2 && u.lengthOffsets[1].line == 14);
  CAM_ASSERT(u.diameterOffsets.size() == 1);
  CAM_EXPECT(u.diameterOffsets[0].value == 1 && u.diameterOffsets[0].activeTool == 1 && u.diameterOffsets[0].line == 9);
  CAM_ASSERT(u.workOffsets.size() == 1);
  CAM_EXPECT(u.workOffsets[0].code == "G54" && u.workOffsets[0].line == 6 && u.workOffsets[0].program == "O1");
}

CAM_TEST(ProgramScan, ToolTrackingAndBlockDelete) {
  const char* program =
      "T5\n"            // 1: preselect only
      "G43 H5 Z10.\n"   // 2: spindle tool unknown (no M6 yet)
      "M6\n"            // 3: T5 in the spindle
      "G43 H5 Z10.\n"   // 4
      "/T7 M6\n"        // 5: block delete
      "G154 P12 G43 H5\n"  // 6
      "M30\n"           // 7
      "N100 G43 H5\n";  // 8: after M30 (subroutine body): tool unknown
  const ProgramUsage on = scanProgramUsage(program, "O1", true);
  CAM_ASSERT(on.lengthOffsets.size() == 4);
  CAM_EXPECT(on.lengthOffsets[0].activeTool == 0);
  CAM_EXPECT(on.lengthOffsets[1].activeTool == 5);
  CAM_EXPECT(on.lengthOffsets[2].activeTool == 5 && on.lengthOffsets[2].line == 6);
  CAM_EXPECT(on.lengthOffsets[3].activeTool == 0 && on.lengthOffsets[3].line == 8);
  CAM_ASSERT(on.workOffsets.size() == 1);
  CAM_EXPECT(on.workOffsets[0].code == "G154 P12");
  CAM_EXPECT(on.toolCalls.size() == 1);
  const ProgramUsage off = scanProgramUsage(program, "O1", false);
  CAM_ASSERT(off.toolCalls.size() == 2);
  CAM_EXPECT(off.lengthOffsets[2].activeTool == 7);
}

CAM_TEST(ProgramScan, ProblemsAreCannotVerify) {
  const char* program =
      "G43 H#101\n"      // 1: macro
      "G10 L2 P1 X0\n"   // 2: offsets changed by the program
      "G154 G0 X0\n"     // 3: no P
      "G110 X0\n"        // 4: G110-G129 not modelled
      "G1 X0 (open\n"    // 5: unterminated comment
      "G1 X0 F100\n";    // 6: fine
  const ProgramUsage u = scan(program);
  CAM_ASSERT(u.problems.size() == 5);
  for (int i = 0; i < 5; ++i) CAM_EXPECT(u.problems[static_cast<std::size_t>(i)].line == i + 1);
  Setup s = viseBasicSetup();
  const auto issues = prerunCheck(s, u);
  int scanIssues = 0;
  for (const Issue& i : issues)
    if (i.kind == IssueKind::kProgramScan) {
      ++scanIssues;
      CAM_EXPECT(i.severity == Severity::kCannotVerify);
    }
  CAM_EXPECT(scanIssues == 5);
}

// --- pre-run check -----------------------------------------------------------------------------------

CAM_TEST(PrerunCheck, CleanSetupHasNoIssues) {
  EXPECT_NO_ISSUES(check(viseBasicSetup(), kClean));
  EXPECT_NO_ISSUES(prerunCheck(viseBasicSetup(), ProgramUsage{}));
}

CAM_TEST(PrerunCheck, ToolCalledButMissing) {
  std::string p = kClean;
  p.replace(p.find("T2 M06"), 6, "T9 M06");
  p.replace(p.find("G43 H2"), 6, "G43 H9");
  const auto issues = check(viseBasicSetup(), p);
  EXPECT_ISSUE(issues, IssueKind::kUnknownTool, Severity::kError, 13);
  EXPECT_ISSUE(issues, IssueKind::kMissingLengthOffset, Severity::kError, 14);  // H9 not set either
}

CAM_TEST(PrerunCheck, LengthOffsetUnsetOrZero) {
  Setup s = viseBasicSetup();
  s.job.lengthOffsets.erase(2);
  EXPECT_ISSUE(check(s, kClean), IssueKind::kMissingLengthOffset, Severity::kError, 14);
  Setup z = viseBasicSetup();
  z.job.lengthOffsets[2] = {0.25, -0.25};  // geometry + wear == 0: a cleared register
  EXPECT_ISSUE(check(z, kClean), IssueKind::kMissingLengthOffset, Severity::kError, 14);
}

CAM_TEST(PrerunCheck, DiameterOffsetUnsetOrZero) {
  Setup s = viseBasicSetup();
  s.job.diameterOffsets.erase(1);
  EXPECT_ISSUE(check(s, kClean), IssueKind::kMissingDiameterOffset, Severity::kError, 9);
  Setup z = viseBasicSetup();
  z.job.diameterOffsets[1] = {0.0, 0.0};
  EXPECT_ISSUE(check(z, kClean), IssueKind::kMissingDiameterOffset, Severity::kError, 9);
}

CAM_TEST(PrerunCheck, HMustMatchTWhenTheShopSaysSo) {
  std::string p = kClean;
  p.replace(p.find("G43 H2"), 6, "G43 H1");  // T2 in the spindle with H1: the classic crash
  Setup s = viseBasicSetup();
  EXPECT_ISSUE(check(s, p), IssueKind::kLengthOffsetNotTool, Severity::kError, 14);
  s.machine.shopRules.hMustMatchT = false;
  EXPECT_NO_ISSUES(check(s, p));
  // Spindle tool unknown (H before any M6): cannot verify the rule.
  Setup r = viseBasicSetup();
  EXPECT_ISSUE(check(r, "G43 H1 Z10.\n"), IssueKind::kLengthOffsetNotTool, Severity::kCannotVerify, 1);
}

CAM_TEST(PrerunCheck, DMustMatchTWhenTheShopSaysSo) {
  // tests/hsim F10: G41 D11 with T1 in the spindle.
  std::string p = kClean;
  p.replace(p.find("G41 D01"), 7, "G41 D11");
  Setup s = viseBasicSetup();
  EXPECT_ISSUE(check(s, p), IssueKind::kDiameterOffsetNotTool, Severity::kError, 9);
  s.machine.shopRules.dMustMatchT = false;
  EXPECT_NO_ISSUES(check(s, p));
}

CAM_TEST(PrerunCheck, WorkOffsets) {
  // Used but not set.
  std::string p = kClean;
  p.replace(p.find("G54"), 3, "G55");
  EXPECT_ISSUE(check(viseBasicSetup(), p), IssueKind::kMissingWorkOffset, Severity::kError, 6);
  // X outside travel (tests/hsim F08 style: wrong G54).
  Setup x = viseBasicSetup();
  x.job.workOffsets[0].value.x = 35.0;
  EXPECT_ISSUE(check(x, kClean), IssueKind::kWorkOffsetOutsideTravel, Severity::kError, 0);
  Setup y = viseBasicSetup();
  y.job.workOffsets[0].value.y = -500.0;
  EXPECT_ISSUE(check(y, kClean), IssueKind::kWorkOffsetOutsideTravel, Severity::kError, 0);
  // Z0 with an H the program uses puts the gauge line outside Z travel (tests/hsim F07: H1 950).
  Setup z = viseBasicSetup();
  z.job.lengthOffsets[1] = {950.0, 0.0};
  const auto zi = check(z, kClean);
  EXPECT_ISSUE(zi, IssueKind::kWorkOffsetOutsideTravel, Severity::kError, 0);
  CAM_EXPECT(zi[0].message.find("H1") != std::string::npos);
  // An H the program does not use is not checked against travel.
  Setup unused = viseBasicSetup();
  unused.job.lengthOffsets[11] = {950.0, 0.0};
  EXPECT_NO_ISSUES(check(unused, kClean));
}

CAM_TEST(PrerunCheck, ToolGeometry) {
  Setup s = viseBasicSetup();
  s.job.tools[0].assembly.cutter.fluteLength = 0.0;
  EXPECT_ISSUE(check(s, kClean), IssueKind::kFluteLengthMissing, Severity::kError, 0);
  Setup h = viseBasicSetup();
  h.job.tools[1].assembly.holder.profile.clear();
  EXPECT_ISSUE(check(h, kClean), IssueKind::kToolGeometryMissing, Severity::kError, 0);
  Setup n = viseBasicSetup();
  n.job.tools[4].number = 21;  // test machine has 20 pockets
  EXPECT_ISSUE(check(n, kClean), IssueKind::kToolNumberOutOfRange, Severity::kError, 0);
}

CAM_TEST(PrerunCheck, MachineProblems) {
  Setup m = viseBasicSetup();
  m.job.machineId = "other";
  EXPECT_ISSUE(check(m, kClean), IssueKind::kMachineMismatch, Severity::kError, 0);

  // An inch control (Setting 9) is modelled: no profile issue.
  Setup inch = viseBasicSetup();
  inch.machine.profile.powerUpUnits = Units::kInch;
  for (const Issue& i : check(inch, kClean)) CAM_EXPECT(i.kind != IssueKind::kUnsupportedProfile);

  Setup unloaded = viseBasicSetup();
  unloaded.machine.machine.bodies[0].mesh = Mesh{};
  EXPECT_ISSUE(check(unloaded, kClean), IssueKind::kMachineInvalid, Severity::kError, 0);
}

CAM_TEST(PrerunCheck, PlaceholderMachineCannotVerify) {
  auto shop = parseMachineFile(testdata::shopMachineText());
  CAM_ASSERT(shop.ok());
  Setup s = viseBasicSetup();
  s.machine = shop.value();
  s.job.machineId = s.machine.id;
  const auto issues = check(s, kClean);
  std::size_t placeholders = 0;
  for (const Issue& i : issues) {
    if (i.kind == IssueKind::kPlaceholderData) {
      ++placeholders;
      CAM_EXPECT(i.severity == Severity::kCannotVerify);
      CAM_EXPECT(i.message.find("PLACEHOLDER") != std::string::npos);
    }
  }
  CAM_EXPECT(placeholders == s.machine.placeholders.size());
}

CAM_TEST(PrerunCheck, OrderIsDeterministic) {
  Setup s = viseBasicSetup();
  s.job.machineId = "other";
  s.job.lengthOffsets.erase(1);
  std::string p = kClean;
  p.replace(p.find("T2 M06"), 6, "T9 M06");
  const auto a = check(s, p);
  const auto b = check(s, p);
  CAM_ASSERT(a.size() == b.size() && a.size() >= 3);
  for (std::size_t i = 0; i < a.size(); ++i) CAM_EXPECT(a[i].message == b[i].message && a[i].line == b[i].line);
  CAM_EXPECT(a[0].kind == IssueKind::kMachineMismatch);  // setup issues first
  for (std::size_t i = 2; i < a.size(); ++i) CAM_EXPECT(a[i - 1].line <= a[i].line);
}

// --- simulation inputs ---------------------------------------------------------------------------------

CAM_TEST(SimulationInputs, BuiltFromTheSetup) {
  Setup s = viseBasicSetup();
  s.job.diameterOffsets[1] = {10.0, -0.02};
  s.job.subprograms = {{1000, "O1000.nc"}};
  auto r = buildSimulationInputs(s, {{1000, "O1000\nG0 X0\nM99\n"}});
  if (!r.ok()) testing::reportFailure(__FILE__, __LINE__, r.error().message);
  CAM_ASSERT(r.ok());
  const sim::InterpOptions& o = r.value().options;
  CAM_EXPECT(o.peckClearance == 1.0 && o.chipBreakRetract == 0.5 && o.arcRadiusTolerance == 0.002);
  CAM_EXPECT(o.blockDelete && o.maxSubprogramNesting == 4 && o.compMaxNonPlaneBlocks == 1);
  CAM_EXPECT(o.dOffsetMeasure == sim::DOffsetMeasure::kDiameter);
  CAM_EXPECT(o.compStartup == sim::CompStartup::kTypeA);
  CAM_EXPECT_NEAR(o.dOffsets.at(1), 9.98, 1e-12);
  CAM_EXPECT(o.dOffsets.at(11) == 3.0 && o.dOffsets.size() == 5);
  CAM_EXPECT(o.subprograms.at(1000).find("M99") != std::string::npos);
  const auto& a = r.value().assemblies;
  CAM_ASSERT(a.size() == 5 && a.count(3));
  CAM_EXPECT(a.at(3).cutter.fluteLength == 50.0 && a.at(3).gaugeLength == 115.0);
}

CAM_TEST(SimulationInputs, InterpreterRunsWithTheBuiltOptions) {
  auto r = buildSimulationInputs(viseBasicSetup(), {});
  CAM_ASSERT(r.ok());
  auto run = sim::interpret(kClean, r.value().options);
  if (!run.ok()) testing::reportFailure(__FILE__, __LINE__, run.error().message);
  CAM_ASSERT(run.ok());
  CAM_EXPECT(run.value().reachedEnd);
  // The shop placeholder machine leaves Setting 40 unset: comp is refused (fail closed).
  auto shop = parseMachineFile(testdata::shopMachineText());
  CAM_ASSERT(shop.ok());
  Setup s = viseBasicSetup();
  s.machine = shop.value();
  auto unset = buildSimulationInputs(s, {});
  CAM_ASSERT(unset.ok());
  CAM_EXPECT(!sim::interpret(kClean, unset.value().options).ok());
}

CAM_TEST(SimulationInputs, InchControlAndProfileValues) {
  Setup inch = viseBasicSetup();
  inch.machine.profile.powerUpUnits = Units::kInch;
  inch.machine.profile.g83RetractAboveR = 0.12954;
  auto i = buildSimulationInputs(inch, {});
  CAM_ASSERT(i.ok());
  CAM_EXPECT(i.value().options.controlInInch);
  CAM_EXPECT(!i.value().options.allowInchPrograms);
  CAM_EXPECT_NEAR(i.value().options.peckRetractAboveR, 0.12954, 1e-12);

  // Comp geometry is Fanuc-style only: any other Setting 58 leaves G41/G42 refused.
  Setup yasnac = viseBasicSetup();
  yasnac.machine.profile.compStyle = CompStyle::kYasnac;
  auto y = buildSimulationInputs(yasnac, {});
  CAM_ASSERT(y.ok());
  CAM_EXPECT(y.value().options.compStartup == sim::CompStartup::kUnset);
}

CAM_TEST(SimulationInputs, Refusals) {
  Setup s = viseBasicSetup();
  s.job.subprograms = {{1000, "O1000.nc"}};
  auto missing = buildSimulationInputs(s, {});
  CAM_EXPECT(!missing.ok() && missing.error().code == ErrorCode::kNotFound);
  auto extra = buildSimulationInputs(viseBasicSetup(), {{2000, "M99\n"}});
  CAM_EXPECT(!extra.ok() && extra.error().code == ErrorCode::kInvalidArgument);
}
