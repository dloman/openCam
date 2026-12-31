// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
// Pre-run validation (tasks/V7.md), the program scan it uses, and the simulation inputs built
// from a setup.
#include <cmath>
#include <cstdio>
#include <numbers>
#include <string>
#include <vector>

#include "engine/sim/controller/dialect.h"
#include "engine/sim/interp/gcode_interpreter.h"
#include "engine/sim/interp/haas_profile.h"
#include "engine/sim/setup/prerun_check.h"
#include "engine/sim/setup/v3_dialect.h"
#include "engine/sim/setup/setup_test_data.h"
#include "engine/testing/cam_test.h"
#include "engine/testing/data_file.h"

using namespace cam;
using namespace cam::sim::setup;
using testdata::viseBasicSetup;

namespace {

// A setting value of the options' dialect as text: "unset", "true", "false", "%g", or the text.
// "<none>" without a dialect, "<missing>" for a setting the profile does not declare.
std::string settingOf(const sim::InterpOptions& o, const char* name) {
  if (!o.dialect) return "<none>";
  auto it = o.dialect->settings.find(name);
  if (it == o.dialect->settings.end()) return "<missing>";
  const sim::controller::SettingValue& v = it->second.value;
  using K = sim::controller::SettingValue::Kind;
  switch (v.kind) {
    case K::kUnset: return "unset";
    case K::kBool: return v.boolean ? "true" : "false";
    case K::kNumber: {
      char buf[40];
      std::snprintf(buf, sizeof buf, "%g", v.number);
      return buf;
    }
    case K::kText: return v.text;
  }
  return "?";
}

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

// The Haas classic dialect the test machine (a version 3 file) means: what the scan reads codes with.
const sim::controller::Dialect* haas() {
  static const std::shared_ptr<const sim::controller::Dialect> d = [] {
    auto m = parseMachineFile(testdata::testMachineText());
    auto r = machineDialect(m.value());
    if (!r.ok()) testing::reportFailure(__FILE__, __LINE__, r.error().message);
    return r.value();
  }();
  return d.get();
}

ProgramUsage scan(const std::string& text) { return scanProgramUsage(text, "O1", /*blockDelete=*/true, haas()); }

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
  const ProgramUsage on = scanProgramUsage(program, "O1", true, haas());
  CAM_ASSERT(on.lengthOffsets.size() == 4);
  CAM_EXPECT(on.lengthOffsets[0].activeTool == 0);
  CAM_EXPECT(on.lengthOffsets[1].activeTool == 5);
  CAM_EXPECT(on.lengthOffsets[2].activeTool == 5 && on.lengthOffsets[2].line == 6);
  CAM_EXPECT(on.lengthOffsets[3].activeTool == 0 && on.lengthOffsets[3].line == 8);
  CAM_ASSERT(on.workOffsets.size() == 1);
  CAM_EXPECT(on.workOffsets[0].code == "G154 P12");
  CAM_EXPECT(on.toolCalls.size() == 1);
  const ProgramUsage off = scanProgramUsage(program, "O1", false, haas());
  CAM_ASSERT(off.toolCalls.size() == 2);
  CAM_EXPECT(off.lengthOffsets[2].activeTool == 7);
  // The block-delete line is listed whichever way the switch is.
  for (const ProgramUsage* u : {&on, &off}) {
    CAM_ASSERT(u->blockDeleteLines.size() == 1);
    CAM_EXPECT(u->blockDeleteLines[0].line == 5 && u->blockDeleteLines[0].program == "O1");
  }
}

// block_delete "either": both positions when a text has a block-delete line (ON first), one run
// standing for both otherwise; a fixed switch is one run. A comment before the slash still makes
// it a block-delete line (the interpreter strips comments first); a slash later in the line does not.
CAM_TEST(ProgramScan, BlockDeleteRuns) {
  ControllerProfile p;
  ProgramUsage none = scanProgramUsage("G0 X0\n(a / comment)\nG1 X1 F100. ; / note\n", "", true, haas());
  CAM_EXPECT(none.blockDeleteLines.empty());
  ProgramUsage sub = scanProgramUsage("O1000\n  (check) / M0\nM99\n", "O1000", true, haas());
  CAM_ASSERT(sub.blockDeleteLines.size() == 1);
  CAM_EXPECT(sub.blockDeleteLines[0].line == 2);
  p.blockDelete = true;
  CAM_EXPECT(blockDeleteRuns(p, sub) == std::vector<BlockDeleteRun>{BlockDeleteRun::kOn});
  p.blockDelete = false;
  CAM_EXPECT(blockDeleteRuns(p, sub) == std::vector<BlockDeleteRun>{BlockDeleteRun::kOff});
  p.blockDeleteEither = true;
  CAM_EXPECT(blockDeleteRuns(p, none) == std::vector<BlockDeleteRun>{BlockDeleteRun::kBoth});
  ProgramUsage merged = none;
  mergeUsage(merged, sub);  // a subprogram with a slash line counts
  CAM_EXPECT((blockDeleteRuns(p, merged) == std::vector<BlockDeleteRun>{BlockDeleteRun::kOn, BlockDeleteRun::kOff}));
  CAM_EXPECT(std::string(blockDeleteRunName(BlockDeleteRun::kBoth)) == "both");
}

CAM_TEST(ProgramScan, ProblemsAreCannotVerify) {
  const char* program =
      "G43 H#101\n"      // 1: macro
      "G154 G0 X0\n"     // 2: no P
      "G55.5 X0\n"       // 3: not a work offset code
      "G1 X0 (open\n"    // 4: unterminated comment
      "G1 X0 [1]\n"      // 5: expression
      "G10 L2 P1 X0\n"   // 6: fine: G10 is modelled (V4 applies offset changes)
      "G110 X0\n";       // 7: fine: G110 = G154 P1
  const ProgramUsage u = scan(program);
  CAM_ASSERT(u.problems.size() == 5);
  for (int i = 0; i < 5; ++i) CAM_EXPECT(u.problems[static_cast<std::size_t>(i)].line == i + 1);
  CAM_ASSERT(u.workOffsets.size() == 1);
  CAM_EXPECT(u.workOffsets[0].code == "G154 P1" && u.workOffsets[0].line == 7);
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
  // Without the shop rule the length check still catches it: H1 is 95, T2 is 90 long.
  const auto noRule = check(s, p);
  EXPECT_ISSUE(noRule, IssueKind::kToolLengthMismatch, Severity::kError, 14);
  CAM_EXPECT(noRule.size() == 1);
  // A tool whose length matches another H is not a length problem, only a rule problem.
  s.job.lengthOffsets[1] = {90.0, 0.0};
  s.job.tools[0].assembly.gaugeLength = 90.0;
  std::string q = kClean;
  q.replace(q.find("G43 H2"), 6, "G43 H1");
  q.replace(q.find("G43 H01"), 7, "G43 H02");  // T1 with H2 (90) and T2 with H1 (90): lengths agree
  EXPECT_NO_ISSUES(check(s, q));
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
  // X outside travel (tests/hsim F08 style: wrong G54), reported on the line that first selects
  // G54 (line 6).
  Setup x = viseBasicSetup();
  x.job.workOffsets[0].value.x = 35.0;
  EXPECT_ISSUE(check(x, kClean), IssueKind::kWorkOffsetOutsideTravel, Severity::kError, 6);
  Setup y = viseBasicSetup();
  y.job.workOffsets[0].value.y = -500.0;
  EXPECT_ISSUE(check(y, kClean), IssueKind::kWorkOffsetOutsideTravel, Severity::kError, 6);
  // A program that never names a work offset runs in G54 (power-up): no line to point at.
  EXPECT_ISSUE(check(x, "T1 M06\nG43 H1 Z25.\n"), IssueKind::kWorkOffsetOutsideTravel, Severity::kError, 0);
  // A work offset the program does not use is still checked, as a setup issue.
  Setup unusedWo = viseBasicSetup();
  unusedWo.job.workOffsets.push_back({"G55", {35.0, -200.0, -400.0}});
  EXPECT_ISSUE(check(unusedWo, kClean), IssueKind::kWorkOffsetOutsideTravel, Severity::kError, 0);
  // Z0 with an H the program uses puts the gauge line outside Z travel (tests/hsim F07: H1 950).
  Setup z = viseBasicSetup();
  z.job.lengthOffsets[1] = {950.0, 0.0};
  const auto zi = check(z, kClean);
  // Reported where G54 and H1 are first both in effect: the G43 H01 line (7), after G54 (6).
  EXPECT_ISSUE(zi, IssueKind::kWorkOffsetOutsideTravel, Severity::kError, 7);
  CAM_EXPECT(zi[0].message.find("H1") != std::string::npos);
  EXPECT_ISSUE(zi, IssueKind::kToolLengthMismatch, Severity::kError, 7);  // and why: H1 is not T1's length
  // An H the program does not use is not checked against travel.
  Setup unused = viseBasicSetup();
  unused.job.lengthOffsets[11] = {950.0, 0.0};
  EXPECT_NO_ISSUES(check(unused, kClean));
}

// Fault injection for the tool length check: the shop's table setter setup (H = S + L, G54 Z
// from the setter top), correct H values pass, a wrong H on one tool is caught on its G43 line.
CAM_TEST(PrerunCheck, ToolLengthCheckWithTableSetter) {
  const double S = -305.0;
  Setup s = viseBasicSetup();
  s.job.toolLengthReference = {ToolLengthReferenceKind::kTableSetter, S};
  s.job.workOffsets[0].value.z = -400.0 - S;  // same part zero as the tool_length job
  for (auto& [n, r] : s.job.lengthOffsets) r.geometry += S;  // H = S + L, as TOOL OFFSET MESUR stores it
  EXPECT_NO_ISSUES(check(s, kClean));

  // Wear within the tolerance (0.05 mm) passes; beyond it fails.
  Setup worn = s;
  worn.job.lengthOffsets[2].wear = -0.04;
  EXPECT_NO_ISSUES(check(worn, kClean));
  worn.job.lengthOffsets[2].wear = -0.06;
  EXPECT_ISSUE(check(worn, kClean), IssueKind::kToolLengthMismatch, Severity::kError, 14);

  // T2 touched off wrong by 2 mm (or the wrong tool put in pocket 2).
  Setup bad = s;
  bad.job.lengthOffsets[2].geometry -= 2.0;
  const auto issues = check(bad, kClean);
  EXPECT_ISSUE(issues, IssueKind::kToolLengthMismatch, Severity::kError, 14);
  CAM_EXPECT(issues.size() == 1);  // T1 / H1 on line 7 still passes
  const std::string& msg = issues[0].message;
  CAM_EXPECT(msg.find("H2 -217") != std::string::npos);           // the H value
  CAM_EXPECT(msg.find("setter top Z -305") != std::string::npos);  // S
  CAM_EXPECT(msg.find("tool length 88 mm") != std::string::npos);  // H - S
  CAM_EXPECT(msg.find("gauge length 90 mm") != std::string::npos); // the real tool
  CAM_EXPECT(msg.find("2 mm below") != std::string::npos);         // the crash direction

  // The same H values read as plain tool lengths (S forgotten) are all wrong.
  Setup forgot = s;
  forgot.job.toolLengthReference = {};
  int mismatches = 0;
  for (const Issue& i : check(forgot, kClean)) mismatches += i.kind == IssueKind::kToolLengthMismatch;
  CAM_EXPECT(mismatches == 2);

  // A wrong setter top Z shows up on every tool.
  Setup wrongS = s;
  wrongS.job.toolLengthReference.setterTopZ = S + 1.0;
  mismatches = 0;
  for (const Issue& i : check(wrongS, kClean)) mismatches += i.kind == IssueKind::kToolLengthMismatch;
  CAM_EXPECT(mismatches == 2);

  // Spindle tool unknown: the length cannot be checked (cannot verify, not a silent pass).
  s.machine.shopRules.hMustMatchT = false;
  EXPECT_ISSUE(check(s, "G43 H1 Z10.\n"), IssueKind::kToolLengthMismatch, Severity::kCannotVerify, 1);
}

// Fault injection for the shop's reference-tool scheme: T9 (the Haimer, dial at zero-zero,
// Lref = 150 mm) has H9 = 0; every other H = L - Lref (touched off on the setter by macro); G54 Z
// is the machine Z with the Haimer on the part, so part zero is at G54.z - Lref.
CAM_TEST(PrerunCheck, ToolLengthCheckWithReferenceTool) {
  const double L = 150.0;
  Setup s = viseBasicSetup();
  s.job.toolLengthReference = {ToolLengthReferenceKind::kReferenceTool, 0.0, 9, L};
  s.job.workOffsets[0].value.z = -400.0 + L;  // same part zero as the tool_length job
  for (auto& [n, r] : s.job.lengthOffsets) r.geometry -= L;  // H = L - Lref
  s.job.lengthOffsets[9] = {0.0, 0.0};                       // the reference tool itself
  EXPECT_NO_ISSUES(check(s, kClean));

  // T2 touched off 2 mm wrong.
  Setup bad = s;
  bad.job.lengthOffsets[2].geometry -= 2.0;
  const auto issues = check(bad, kClean);
  EXPECT_ISSUE(issues, IssueKind::kToolLengthMismatch, Severity::kError, 14);
  CAM_EXPECT(issues.size() == 1);
  CAM_EXPECT(issues[0].message.find("plus reference tool T9 length 150") != std::string::npos);
  CAM_EXPECT(issues[0].message.find("2 mm below") != std::string::npos);

  // The reference tool's own H not zero: reported once, as a setup issue.
  Setup refOff = s;
  refOff.job.lengthOffsets[9].wear = 0.3;
  const auto r2 = check(refOff, kClean);
  EXPECT_ISSUE(r2, IssueKind::kToolLengthMismatch, Severity::kError, 0);
  CAM_EXPECT(r2[0].message.find("reference tool, so its H must be 0") != std::string::npos);

  // The same H values read as plain tool lengths (scheme forgotten) are all wrong.
  Setup forgot = s;
  forgot.job.toolLengthReference = {};
  int mismatches = 0;
  for (const Issue& i : check(forgot, kClean)) mismatches += i.kind == IssueKind::kToolLengthMismatch;
  CAM_EXPECT(mismatches == 2);

  // A wrong reference length shows up on every tool.
  Setup wrongL = s;
  wrongL.job.toolLengthReference.referenceGaugeLength = L + 1.0;
  mismatches = 0;
  for (const Issue& i : check(wrongL, kClean)) mismatches += i.kind == IssueKind::kToolLengthMismatch;
  CAM_EXPECT(mismatches == 2);
}

CAM_TEST(PrerunCheck, JobPlaceholdersCannotVerify) {
  Setup s = viseBasicSetup();
  s.job.placeholders = {{"work_offsets.G54", "not read off the control yet"}};
  const auto issues = check(s, kClean);
  EXPECT_ISSUE(issues, IssueKind::kPlaceholderData, Severity::kCannotVerify, 0);
  CAM_EXPECT(issues[0].message.find("job value work_offsets.G54 is a PLACEHOLDER") != std::string::npos);
}

CAM_TEST(PrerunCheck, ShopTemplateIsCannotVerifyOnly) {
  auto machine = parseMachineFile(testdata::shopMachineText());
  auto job = parseJobFile(testdata::jobText("shop_template"));
  CAM_ASSERT(machine.ok() && job.ok());
  Setup s{machine.value(), job.value()};
  const char* program =
      "%\nO1000\nG20 G90 G17 G40 G49 G80\nT2 M06\nG00 G54 X0. Y0. S5000 M03\nG43 H02 Z1.\nG01 Z-0.1 F10.\n"
      "G41 D02 X1. F20.\nG40 X0.\nG00 Z1.\nT3 M06\nG43 H03 Z1.\nG81 Z-0.5 R0.1 F5.\nG80\n"
      "T4 M06\nS800 M03\nG43 H04 Z1.\nG85 Z-0.5 R0.1 F3.\nG80\nM30\n%\n";
  const auto issues = check(s, program);
  std::size_t jobPlaceholders = 0;
  for (const Issue& i : issues) {
    if (i.severity != Severity::kCannotVerify)
      testing::reportFailure(__FILE__, __LINE__, "template reports more than cannot verify:" + describe(issues));
    if (i.kind == IssueKind::kPlaceholderData && i.message.rfind("job value", 0) == 0) ++jobPlaceholders;
  }
  CAM_EXPECT(jobPlaceholders == s.job.placeholders.size());
  CAM_EXPECT(jobPlaceholders >= 10);
  CAM_EXPECT(s.job.boringBars.size() == 1 && s.job.boringBars[0].tool == 4);  // T4, a placeholder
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

// Inventory gap 2: a machine whose controller has no dialect hsim implements is "cannot verify"
// before the run, with one setup issue that names the controller. The Haas dialect is the only
// row of implementedDialects() today.
CAM_TEST(PrerunCheck, ControllerWithoutImplementedDialect) {
  CAM_ASSERT(implementedDialects().size() == 1);
  CAM_EXPECT(implementedDialects()[0].controller == ControllerFamily::kHaas);
  CAM_EXPECT(findImplementedDialect(ControllerFamily::kHaas) == &implementedDialects()[0]);
  Setup haas = viseBasicSetup();
  CAM_ASSERT(haas.machine.machine.controller == ControllerFamily::kHaas);
  for (const Issue& i : check(haas, kClean)) {
    CAM_EXPECT(i.kind != IssueKind::kUnsupportedController);
    CAM_EXPECT(i.kind != IssueKind::kCycleNotInDialect);
  }
  for (ControllerFamily c : {ControllerFamily::kFanuc, ControllerFamily::kLinuxCnc, ControllerFamily::kGrbl,
                             ControllerFamily::kSiemens, ControllerFamily::kHeidenhain}) {
    CAM_EXPECT(findImplementedDialect(c) == nullptr);
    Setup s = viseBasicSetup();
    s.machine.machine.controller = c;
    const auto issues = check(s, kClean);
    EXPECT_ISSUE(issues, IssueKind::kUnsupportedController, Severity::kCannotVerify, 0);
    for (const Issue& i : issues)
      if (i.kind == IssueKind::kUnsupportedController) {
        CAM_EXPECT(i.message.find(std::string("\"") + controllerFamilyName(c) + "\"") != std::string::npos);
        CAM_EXPECT(i.message.find("hsim implements no G-code dialect for this controller") != std::string::npos);
        CAM_EXPECT(i.message.find("\"haas\" (Haas classic") != std::string::npos);
      }
  }
}

// The InfiMaker K1 placeholder says "controller": "fanuc" (a guess): refused with that message.
CAM_TEST(PrerunCheck, InfimakerK1RefusedForItsController) {
  auto k1 = parseMachineFile(testing::readDataFile("fixtures/hsim/v3/infimaker_k1.machine.json"));
  CAM_ASSERT(k1.ok());
  Setup s = viseBasicSetup();
  s.machine = k1.value();
  const auto issues = check(s, kClean);
  EXPECT_ISSUE(issues, IssueKind::kUnsupportedController, Severity::kCannotVerify, 0);
  for (const Issue& i : issues) {
    if (i.kind == IssueKind::kUnsupportedController)
      CAM_EXPECT(i.message.rfind("machine controller \"fanuc\": hsim implements no G-code dialect", 0) == 0);
    CAM_EXPECT(i.kind != IssueKind::kCycleNotInDialect);  // not checked without a dialect
  }
}

// Gap 3 (RFC 0011 decision 3): capabilities.cycles is a post setting and must be a subset of the
// dialect's cycles; one "cannot verify" setup issue per cycle the dialect lacks.
CAM_TEST(PrerunCheck, CapabilityCyclesSubsetOfDialect) {
  Setup s = viseBasicSetup();
  s.machine.machine.capabilities.cycles = implementedDialects()[0].cycles;  // every cycle: fine
  for (const Issue& i : check(s, kClean)) CAM_EXPECT(i.kind != IssueKind::kCycleNotInDialect);
  s.machine.machine.capabilities.cycles = {"G81", "G87", "G83"};
  const auto issues = check(s, kClean);
  EXPECT_ISSUE(issues, IssueKind::kCycleNotInDialect, Severity::kCannotVerify, 0);
  for (const Issue& i : issues)
    if (i.kind == IssueKind::kCycleNotInDialect)
      CAM_EXPECT(i.message.find("capabilities.cycles names \"G87\"") != std::string::npos);
  s.machine.machine.capabilities.cycles = {"g81", "G88"};  // exact names only: both refused
  int n = 0;
  for (const Issue& i : check(s, kClean)) n += i.kind == IssueKind::kCycleNotInDialect;
  CAM_EXPECT(n == 2);
  s.machine.machine.capabilities.cycles = {};
  for (const Issue& i : check(s, kClean)) CAM_EXPECT(i.kind != IssueKind::kCycleNotInDialect);
}

// The dialect's cycle list is the interpreter's canned-cycle set: each listed cycle is accepted
// as a G code (it may still fail for its words), and cycles not listed are "unsupported G code".
CAM_TEST(PrerunCheck, DialectCyclesMatchTheInterpreter) {
  auto inputs = buildSimulationInputs(viseBasicSetup(), {});
  CAM_ASSERT(inputs.ok());
  const sim::InterpOptions options = inputs.value().options;
  auto accepted = [&](const std::string& code) {
    const std::string prog = "G21 G90 G54 G17\nG00 X0 Y0 Z10.\nG98 " + code + " X1. Y1. Z-1. R2. Q1. P0.1 F100.\nG80\nM30\n";
    auto r = sim::interpret(prog, options);
    return r.ok() || r.error().message.find("unsupported G code " + code) == std::string::npos;
  };
  for (const std::string& c : implementedDialects()[0].cycles)
    if (!accepted(c)) testing::reportFailure(__FILE__, __LINE__, "dialect lists " + c + " but the interpreter refuses it");
  for (const char* c : {"G87", "G88", "G75", "G78", "G79", "G80.5"})
    if (accepted(c)) testing::reportFailure(__FILE__, __LINE__, std::string("interpreter accepts ") + c + ", not listed");
}

// Gap 5: g72_first_hole reaches the interpreter. Unset keeps G72 refused; a value lets the
// pipeline run G72.
CAM_TEST(SimulationInputs, G72FirstHoleFromTheProfile) {
  const std::string prog = "G21 G90 G54 G17\nT1 M06\nG00 X0. Y0. Z10. S1000 M03\nG99 G81 Z-3. R2. F100. L0\n"
                           "G72 I10. J30. L3\nG80\nM30\n";
  Setup s = viseBasicSetup();
  CAM_ASSERT(s.machine.profile.g72FirstHole == sim::setup::BoltLineFirstHole::kUnset);
  auto unset = buildSimulationInputs(s, {});
  CAM_ASSERT(unset.ok());
  CAM_EXPECT(settingOf(unset.value().options, "g72_first_hole") == "unset");
  auto refused = sim::interpret(prog, unset.value().options);
  CAM_EXPECT(!refused.ok() && refused.error().message.find("G72") != std::string::npos);
  double firstX[2] = {0, 0};
  int k = 0;
  for (sim::setup::BoltLineFirstHole v : {sim::setup::BoltLineFirstHole::kAtStartPoint, sim::setup::BoltLineFirstHole::kOneSpacingFromStart}) {
    s.machine.profile.g72FirstHole = v;
    auto in = buildSimulationInputs(s, {});
    CAM_ASSERT(in.ok());
    CAM_EXPECT(settingOf(in.value().options, "g72_first_hole") ==
               (v == sim::setup::BoltLineFirstHole::kAtStartPoint ? "at_start_point" : "one_spacing_from_start"));
    auto r = sim::interpret(prog, in.value().options);
    if (!r.ok()) testing::reportFailure(__FILE__, __LINE__, "G72 refused: " + r.error().message);
    CAM_ASSERT(r.ok());
    // First rapid after the cycle definition goes to the first hole.
    const auto& ms = r.value().motions;
    for (std::size_t i = 1; i < ms.size(); ++i)
      if (ms[i].line == 5) { firstX[k] = ms[i].to.x; break; }
    ++k;
  }
  // At the start point vs one spacing (10 mm at 30 degrees) along the line.
  CAM_EXPECT_NEAR(firstX[0], 0.0, 1e-9);
  CAM_EXPECT_NEAR(firstX[1], 10.0 * std::cos(std::numbers::pi / 6), 1e-9);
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
  // The Haas classic profile compiled with the machine file's controller_profile values.
  CAM_ASSERT(o.dialect != nullptr);
  CAM_EXPECT(o.dialect->id == "haas-classic-mill-9x");
  CAM_EXPECT(settingOf(o, "g83_clearance") == "1" && settingOf(o, "g73_retract") == "0.5" &&
             settingOf(o, "arc_radius_tolerance") == "0.002");
  CAM_EXPECT(settingOf(o, "block_delete") == "true" && settingOf(o, "max_subprogram_nesting") == "4" &&
             settingOf(o, "comp_max_non_plane_blocks") == "1");
  CAM_EXPECT(sim::blockDeleteSwitch(o) == true);
  CAM_EXPECT(settingOf(o, "d_offset_measure") == "diameter");
  CAM_EXPECT(settingOf(o, "comp_startup") == "type_a" && settingOf(o, "comp_style") == "fanuc");
  CAM_EXPECT(settingOf(o, "power_up_units") == "mm");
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
  // The shop file says block delete "either": one position per run.
  CAM_EXPECT(!buildSimulationInputs(s, {}).ok());
  s = withBlockDelete(s, BlockDeleteRun::kOn);
  auto unset = buildSimulationInputs(s, {});
  CAM_ASSERT(unset.ok());
  CAM_EXPECT(!sim::interpret(kClean, unset.value().options).ok());
}

// "either" is two runs: buildSimulationInputs refuses it until a position is chosen.
CAM_TEST(SimulationInputs, BlockDeleteEitherNeedsAPosition) {
  Setup s = viseBasicSetup();
  s.machine.profile.blockDeleteEither = true;
  auto refused = buildSimulationInputs(s, {});
  CAM_ASSERT(!refused.ok());
  CAM_EXPECT(refused.error().message.find("either") != std::string::npos);
  for (BlockDeleteRun run : {BlockDeleteRun::kOn, BlockDeleteRun::kOff, BlockDeleteRun::kBoth}) {
    const Setup one = withBlockDelete(s, run);
    CAM_EXPECT(!one.machine.profile.blockDeleteEither);
    auto r = buildSimulationInputs(one, {});
    CAM_ASSERT(r.ok());
    CAM_EXPECT(settingOf(r.value().options, "block_delete") == (run != BlockDeleteRun::kOff ? "true" : "false"));
    CAM_EXPECT(sim::blockDeleteSwitch(r.value().options) == (run != BlockDeleteRun::kOff));
  }
}

CAM_TEST(SimulationInputs, InchControlAndProfileValues) {
  Setup inch = viseBasicSetup();
  inch.machine.profile.powerUpUnits = Units::kInch;
  inch.machine.profile.g83RetractAboveR = 0.12954;
  auto i = buildSimulationInputs(inch, {});
  CAM_ASSERT(i.ok());
  CAM_EXPECT(settingOf(i.value().options, "power_up_units") == "inch");
  CAM_EXPECT(!i.value().options.allowInchPrograms);
  CAM_EXPECT(settingOf(i.value().options, "g83_retract_above_r") == "0.12954");

  // Comp geometry is Fanuc-style only: any other Setting 58 leaves G41/G42 refused.
  Setup yasnac = viseBasicSetup();
  yasnac.machine.profile.compStyle = CompStyle::kYasnac;
  auto y = buildSimulationInputs(yasnac, {});
  CAM_ASSERT(y.ok());
  CAM_EXPECT(settingOf(y.value().options, "comp_style") == "yasnac");
  auto comp = sim::interpret("T1 M06\nG0 G90 G54 X0. Y-5. Z0.\nG41 D1 G1 X0. Y0. F100.\nG40 G0 X0. Y-5.\nM30\n",
                             y.value().options);
  CAM_EXPECT(!comp.ok() && comp.error().message.find("Fanuc-style compensation (Setting 58)") != std::string::npos);
}

// Version 3 profile keys reach the interpreter options; G53 and offset changes are enabled
// because the machine model places them.
CAM_TEST(SimulationInputs, ProfileSettingsReachTheInterpreter) {
  Setup s = viseBasicSetup();
  auto r = buildSimulationInputs(s, {});
  CAM_ASSERT(r.ok());
  const sim::InterpOptions& o = r.value().options;
  CAM_EXPECT(settingOf(o, "g76_g77_shift") == "x_minus");
  CAM_EXPECT(settingOf(o, "coordinate_system") == "persistent_through_reset");  // "haas" in the /3 file
  CAM_EXPECT(settingOf(o, "g154_selects_work_offset") == "true");
  CAM_EXPECT(settingOf(o, "optional_stop") == "on");
  CAM_EXPECT(settingOf(o, "dwell_p_without_decimal") == "milliseconds");
  CAM_EXPECT(o.allowMachineCoordinateMoves && o.allowOffsetChanges);
  s.machine.profile.g76G77Shift = sim::setup::BoringShift::kUnset;
  s.machine.profile.coordinateSystem = sim::setup::CoordinateSystemStyle::kFanuc;
  s.machine.profile.g154SelectsWorkOffset = YesNoSetting::kUnset;
  s.machine.profile.optionalStop = OnOffSetting::kOff;
  s.machine.profile.dwellPWithoutDecimal = DwellPWithoutDecimal::kSeconds;
  auto u = buildSimulationInputs(s, {});
  CAM_ASSERT(u.ok());
  CAM_EXPECT(settingOf(u.value().options, "g76_g77_shift") == "unset");
  CAM_EXPECT(settingOf(u.value().options, "coordinate_system") == "fanuc");
  CAM_EXPECT(settingOf(u.value().options, "g154_selects_work_offset") == "unset");
  CAM_EXPECT(settingOf(u.value().options, "optional_stop") == "off");
  CAM_EXPECT(settingOf(u.value().options, "dwell_p_without_decimal") == "seconds");
  s.machine.profile.g154SelectsWorkOffset = YesNoSetting::kNo;
  s.machine.profile.dwellPWithoutDecimal = DwellPWithoutDecimal::kUnset;
  auto n = buildSimulationInputs(s, {});
  CAM_ASSERT(n.ok());
  CAM_EXPECT(settingOf(n.value().options, "g154_selects_work_offset") == "false");
  CAM_EXPECT(settingOf(n.value().options, "dwell_p_without_decimal") == "unset");
  // G76 with Setting 27 unset is refused by the interpreter; X- is accepted.
  const char* bore = "T1 M06\nG0 G90 G54 X10. Y10. S500 M03\nG43 H01 Z25.\nG76 Z-5. R2. Q1. F50.\nG80\nM30\n";
  CAM_EXPECT(!sim::interpret(bore, u.value().options).ok());
  CAM_EXPECT(sim::interpret(bore, r.value().options).ok());
}

// g52_at_start "unset" is a setup-level "cannot verify" (the control keeps G52 across runs).
CAM_TEST(PrerunCheck, G52AtStartUnset) {
  Setup s = viseBasicSetup();
  EXPECT_NO_ISSUES(check(s, kClean));
  s.job.g52AtStart.reset();
  const auto issues = check(s, kClean);
  CAM_ASSERT(issues.size() == 1);
  CAM_EXPECT(issues[0].kind == IssueKind::kG52AtStartUnset && issues[0].severity == Severity::kCannotVerify &&
             issues[0].line == 0);
  CAM_EXPECT(std::string(issueKindName(IssueKind::kG52AtStartUnset)) == "g52_at_start_unset");
}

CAM_TEST(SimulationInputs, Refusals) {
  Setup s = viseBasicSetup();
  s.job.subprograms = {{1000, "O1000.nc"}};
  auto missing = buildSimulationInputs(s, {});
  CAM_EXPECT(!missing.ok() && missing.error().code == ErrorCode::kNotFound);
  auto extra = buildSimulationInputs(viseBasicSetup(), {{2000, "M99\n"}});
  CAM_EXPECT(!extra.ok() && extra.error().code == ErrorCode::kInvalidArgument);
}

// --- reference tool in the spindle -----------------------------------------------------------

namespace {

// viseBasicSetup with T1 as the reference tool (the shop's Haimer). Other kinds of issue (the
// lengths no longer match the scheme) are not looked at here.
Setup referenceToolSetup() {
  Setup s = viseBasicSetup();
  s.job.toolLengthReference = {ToolLengthReferenceKind::kReferenceTool, 0.0, 1, 150.0};
  return s;
}

std::vector<Issue> onlyKind(const std::vector<Issue>& issues, IssueKind kind) {
  std::vector<Issue> out;
  for (const Issue& i : issues)
    if (i.kind == kind) out.push_back(i);
  return out;
}

}  // namespace

CAM_TEST(ProgramScan, ToolChangesAndSpindleStarts) {
  const ProgramUsage u = scan(kClean);
  CAM_ASSERT(u.toolChanges.size() == 2);
  CAM_EXPECT(u.toolChanges[0].line == 5 && u.toolChanges[0].value == 1);
  CAM_EXPECT(u.toolChanges[1].line == 13 && u.toolChanges[1].value == 2);
  CAM_ASSERT(u.spindleStarts.size() == 1);
  CAM_EXPECT(u.spindleStarts[0].line == 6 && u.spindleStarts[0].code == "M03" && u.spindleStarts[0].activeTool == 1 &&
             u.spindleStarts[0].toolChangeLine == 5);

  // M06 acts before M04 in the same block; tapping and boring cycles turn the spindle; after M30
  // the tool is unknown again.
  const ProgramUsage v = scan("T3 M06 M04\nG84 Z-5. R2. F50.\nG76 Z-5. R2. Q1. F50.\nM30\nM03\n");
  CAM_ASSERT(v.spindleStarts.size() == 4);
  CAM_EXPECT(v.spindleStarts[0].code == "M04" && v.spindleStarts[0].line == 1 && v.spindleStarts[0].activeTool == 3 &&
             v.spindleStarts[0].toolChangeLine == 1);
  CAM_EXPECT(v.spindleStarts[1].code == "G84" && v.spindleStarts[1].line == 2 && v.spindleStarts[1].activeTool == 3);
  CAM_EXPECT(v.spindleStarts[2].code == "G76" && v.spindleStarts[2].line == 3 && v.spindleStarts[2].activeTool == 3);
  CAM_EXPECT(v.spindleStarts[3].code == "M03" && v.spindleStarts[3].line == 5 && v.spindleStarts[3].activeTool == 0 &&
             v.spindleStarts[3].toolChangeLine == 0);

  ProgramUsage merged = scan(kClean);
  mergeUsage(merged, v);
  CAM_EXPECT(merged.toolChanges.size() == 3 && merged.spindleStarts.size() == 5);
}

// The program of kClean loads T1 on line 5 and starts the spindle on line 6: with T1 the
// reference tool (a Haimer), that is an error on line 6 and no warning.
CAM_TEST(PrerunCheck, ReferenceToolSpunIsAnError) {
  const auto issues = onlyKind(check(referenceToolSetup(), kClean), IssueKind::kReferenceToolInSpindle);
  CAM_ASSERT(issues.size() == 1);
  CAM_EXPECT(issues[0].severity == Severity::kError && issues[0].line == 6 && issues[0].program == "O1");
  CAM_EXPECT(issues[0].message.find("M03 turns the spindle with T1") != std::string::npos);

  // M03 in the M06 block, and cycles that turn the spindle (no M03 at all).
  const auto same = onlyKind(check(referenceToolSetup(), "T1 M06 M03\nM30\n"), IssueKind::kReferenceToolInSpindle);
  CAM_ASSERT(same.size() == 1);
  CAM_EXPECT(same[0].severity == Severity::kError && same[0].line == 1);
  const auto tap = onlyKind(check(referenceToolSetup(), "T1 M06\nG00 G90 G54 X10. Y10.\nG43 H01 Z25.\n"
                                                        "G84 Z-5. R2. F50.\nG80\nG77 Z-5. R2. F50.\nM30\n"),
                            IssueKind::kReferenceToolInSpindle);
  CAM_ASSERT(tap.size() == 2);
  CAM_EXPECT(tap[0].severity == Severity::kError && tap[0].line == 4 && tap[0].message.find("G84") == 0);
  CAM_EXPECT(tap[1].severity == Severity::kError && tap[1].line == 6 && tap[1].message.find("G77") == 0);
}

// Loading the reference tool to probe or indicate without turning it is a warning on the M06
// line. A spindle started before the M06, after the next tool change, or where the spindle tool is
// not known is not about the reference tool.
CAM_TEST(PrerunCheck, ReferenceToolLoadedWithoutSpindleIsAWarning) {
  const char* probe =
      "T2 M06\n"                    // 1
      "S1000 M03\n"                 // 2  T2 turning
      "T1 M06\n"                    // 3  Haimer loaded (M06 stops the spindle)
      "G00 G90 G54 X0. Y0.\n"       // 4
      "G43 H01 Z25.\n"              // 5
      "T2 M06\n"                    // 6
      "S1000 M03\n"                 // 7  T2 turning again
      "M30\n"                       // 8
      "M03\n";                      // 9  after M30: tool unknown
  const auto issues = onlyKind(check(referenceToolSetup(), probe), IssueKind::kReferenceToolInSpindle);
  CAM_ASSERT(issues.size() == 2);
  CAM_EXPECT(issues[0].severity == Severity::kWarning && issues[0].line == 3);
  CAM_EXPECT(issues[0].message.find("M06 loads T1, the reference tool") == 0);
  // Line 9 runs only from a call: the spindle tool is not known there, so it may be the
  // reference tool (cannot verify).
  CAM_EXPECT(issues[1].severity == Severity::kCannotVerify && issues[1].line == 9);

  // Loaded twice, spun only the second time: a warning for the first load, an error for the spin.
  const auto twice = onlyKind(check(referenceToolSetup(), "T1 M06\nT2 M06\nT1 M06\nM03\nM30\n"),
                              IssueKind::kReferenceToolInSpindle);
  CAM_ASSERT(twice.size() == 2);
  CAM_EXPECT(twice[0].severity == Severity::kWarning && twice[0].line == 1);
  CAM_EXPECT(twice[1].severity == Severity::kError && twice[1].line == 4);

  // A subprogram does not know its spindle tool by file order: its spindle start cannot be
  // verified (the machine model checks the tool it follows on motions).
  ProgramUsage u = scan("T2 M06\nM98 P1000\nM30\n");
  mergeUsage(u, scanProgramUsage("M03\nM99\n", "O1000", true, haas()));
  const auto sub = onlyKind(prerunCheck(referenceToolSetup(), u), IssueKind::kReferenceToolInSpindle);
  CAM_ASSERT(sub.size() == 1);
  CAM_EXPECT(sub[0].severity == Severity::kCannotVerify && sub[0].program == "O1000" && sub[0].line == 1);

  // Finding E: an M06 inside a call is not seen by file order: after M98 the tool is unknown,
  // so the spindle start after it is "cannot verify" (it was taken to be T2 before).
  const auto after = onlyKind(check(referenceToolSetup(), "T2 M06\nS1000 M03\nM05\nT1\nM98 P1000\nS1000 M03\nM30\n"),
                              IssueKind::kReferenceToolInSpindle);
  CAM_ASSERT(after.size() == 1);
  CAM_EXPECT(after[0].severity == Severity::kCannotVerify && after[0].line == 6);
  const ProgramUsage su = scan("T2 M06\nM97 P100\nG43 H02 Z5.\nM30\n");
  CAM_ASSERT(su.lengthOffsets.size() == 1);
  CAM_EXPECT(su.lengthOffsets[0].activeTool == 0);

  // Other tool length references have no reference tool.
  CAM_EXPECT(onlyKind(check(viseBasicSetup(), probe), IssueKind::kReferenceToolInSpindle).empty());
  CAM_EXPECT(onlyKind(check(viseBasicSetup(), kClean), IssueKind::kReferenceToolInSpindle).empty());

  CAM_EXPECT(std::string(issueKindName(IssueKind::kReferenceToolInSpindle)) == "reference_tool_in_spindle");
  CAM_EXPECT(std::string(severityName(Severity::kWarning)) == "warning");
}

// G28, tool-change and G12/G13 keys, and the job values that place machine home after G28.
CAM_TEST(SimulationInputs, MachineHomeAndPocketPath) {
  Setup s = viseBasicSetup();
  auto r = buildSimulationInputs(s, {});
  CAM_ASSERT(r.ok());
  const sim::InterpOptions& o = r.value().options;
  CAM_EXPECT(settingOf(o, "g28_cancels_length_offset") == "true");
  CAM_EXPECT(settingOf(o, "circular_pocket_path") == "semicircle_lead_in");
  CAM_ASSERT(o.homeWorkOffsets.count("G54") == 1);
  CAM_EXPECT(o.homeWorkOffsets.at("G54") == (Vec3{-350, -200, -400}));
  CAM_ASSERT(o.homeG52AtStart.has_value());
  CAM_EXPECT(*o.homeG52AtStart == (Vec3{0, 0, 0}));
  CAM_EXPECT(o.homeLengthOffsets.at(1) == 95.0 && o.homeLengthOffsets.size() == 5);
  s.machine.profile.g28CancelsLengthOffset = YesNoSetting::kNo;
  s.machine.profile.circularPocketPath = sim::setup::CircularPocketPath::kUnset;
  s.job.g52AtStart.reset();
  auto u = buildSimulationInputs(s, {});
  CAM_ASSERT(u.ok());
  CAM_EXPECT(settingOf(u.value().options, "g28_cancels_length_offset") == "false");
  CAM_EXPECT(settingOf(u.value().options, "circular_pocket_path") == "unset");
  CAM_EXPECT(!u.value().options.homeG52AtStart.has_value());
  s.machine.profile.g28CancelsLengthOffset = YesNoSetting::kUnset;
  auto n = buildSimulationInputs(s, {});
  CAM_ASSERT(n.ok());
  CAM_EXPECT(settingOf(n.value().options, "g28_cancels_length_offset") == "unset");
}

// RFC 0011 card C4: a /3 file's controller_profile is the Haas classic profile's settings, one for
// one; every declared setting gets a value and nothing else; values the profile refuses are errors
// naming the key.
CAM_TEST(V3Dialect, EverySettingOfTheHaasProfileIsMapped) {
  Setup s = viseBasicSetup();
  auto v = v3SettingValues(s.machine);
  CAM_ASSERT(v.ok());
  const auto& profile = sim::haasClassicProfile();
  CAM_ASSERT(profile.ok());
  CAM_EXPECT(v.value().size() == profile.value().settings.size());
  for (const auto& decl : profile.value().settings)
    if (!v.value().count(decl.name)) testing::reportFailure(__FILE__, __LINE__, "not mapped: " + decl.name);
  // Shop rule H must match T is the profile's Setting 15 alarm.
  s.machine.shopRules.hMustMatchT = true;
  auto d = v3Dialect(s.machine);
  CAM_ASSERT(d.ok());
  CAM_ASSERT(d.value()->alarms.size() == 1);
  CAM_EXPECT(d.value()->alarms[0].rule == "h_must_match_t" && d.value()->alarms[0].state.boolean);
  // "either" is not one setting value.
  s.machine.profile.blockDeleteEither = true;
  auto either = v3Dialect(s.machine);
  CAM_ASSERT(!either.ok());
  CAM_EXPECT(either.error().message.find("controller_profile.block_delete") != std::string::npos);
  // A value outside the profile's range: the error names the key, and buildSimulationInputs fails.
  s.machine.profile.blockDeleteEither = false;
  s.machine.profile.g73Retract = 60.0;
  auto range = v3Dialect(s.machine);
  CAM_ASSERT(!range.ok());
  CAM_EXPECT(range.error().message.find("controller_profile.g73_retract: 60 must be <= 50") != std::string::npos);
  CAM_EXPECT(!buildSimulationInputs(Setup{s.machine, viseBasicSetup().job}, {}).ok());
}

// The machine-file key reaches the dialect as unset / false / true (the interpreter accepts G53 Z
// with G43 only for true).
CAM_TEST(SimulationInputs, G53IgnoresLengthOffset) {
  Setup s = viseBasicSetup();
  auto unset = buildSimulationInputs(s, {});
  CAM_ASSERT(unset.ok());
  CAM_EXPECT(settingOf(unset.value().options, "g53_ignores_length_offset") == "unset");
  s.machine.profile.g53IgnoresLengthOffset = YesNoSetting::kNo;
  auto no = buildSimulationInputs(s, {});
  CAM_ASSERT(no.ok());
  CAM_EXPECT(settingOf(no.value().options, "g53_ignores_length_offset") == "false");
  s.machine.profile.g53IgnoresLengthOffset = YesNoSetting::kYes;
  auto yes = buildSimulationInputs(s, {});
  CAM_ASSERT(yes.ok());
  CAM_EXPECT(settingOf(yes.value().options, "g53_ignores_length_offset") == "true");
}

// DPRNT[text] lines (the shop's Fusion post) are read as no words; the words before one are read.
// DPRNT with macro variables is a problem like other macro syntax.
CAM_TEST(ProgramScan, DprntLines) {
  const ProgramUsage u =
      scan("%\nDPRNT[JOB - 1001 - START]\nN10 T2 M6\nN15 DPRNT[OP - FACE T2]\nN20 G0 G43 Z1. H2\n/ DPRNT[X]\nM30\n");
  CAM_EXPECT(u.problems.empty());
  CAM_ASSERT(u.toolChanges.size() == 1 && u.lengthOffsets.size() == 1);
  CAM_EXPECT(u.toolChanges[0].line == 3 && u.lengthOffsets[0].line == 5 && u.lengthOffsets[0].activeTool == 2);
  const ProgramUsage bad = scan("DPRNT[SN #599[44]]\nM30\n");
  CAM_ASSERT(bad.problems.size() == 1);
  CAM_EXPECT(bad.problems[0].line == 1 && bad.problems[0].reason == "macro variables or expressions");
}
