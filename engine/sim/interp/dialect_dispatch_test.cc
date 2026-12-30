// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
//
// RFC 0011 cards C3-C4: the interpreter dispatches on the behaviours of a controller profile, not
// on code numbers, and reads every setting from it. Profiles come from the files in controllers/
// (the Haas classic profile, the K1 skeleton) and from edits of the Haas profile's text.
// - The embedded Haas profile (haas_profile.h) is the file; without a dialect every program is
//   refused.
// - The Haas corpus gives identical results with the dialect compiled from the file and from the
//   embedded profile, with the shop's setting values, and runs to its end.
// - Setting values and their labels come from the dialect (C4): clearances, tolerance, units,
//   nesting, block delete switch, comp; a relabelled setting changes the message.
// - A relabelled profile (G0 -> G100, G81 -> G181, G83 -> G183, M6 -> M106, M8 -> M108) gives the
//   same motions and events for the relabelled program, and refuses the old codes.
// - An "unset" behaviour, an unset literal parameter, unset lexical rules and power-up modes, a
//   comment form the profile does not list and a group conflict the profile does not except are
//   refused (fail closed).
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include "engine/sim/controller/controller_profile.h"
#include "engine/sim/controller/dialect.h"
#include "engine/sim/interp/haas_profile.h"
#include "engine/sim/interp/gcode_interpreter.h"
#include "engine/sim/interp/test_dialect.h"
#include "engine/testing/cam_test.h"
#include "engine/testing/data_file.h"

using namespace cam;
using namespace cam::sim;
namespace ctl = cam::sim::controller;
using namespace cam::sim::testdialect;

namespace {

void fail(const std::string& m) { ::cam::testing::reportFailure(__FILE__, __LINE__, m); }
bool contains(const std::string& s, const std::string& part) { return s.find(part) != std::string::npos; }

std::string haasText() { return ::cam::testing::readDataFile("controllers/haas_classic.controller.json"); }

// Replaces `from` (which must occur exactly once) in `text`.
std::string edit(std::string text, const std::string& from, const std::string& to) {
  const std::size_t at = text.find(from);
  if (at == std::string::npos || text.find(from, at + 1) != std::string::npos) {
    fail("profile edit: '" + from + "' does not occur exactly once");
    return text;
  }
  return text.replace(at, from.size(), to);
}

// Reads and compiles a profile with the given setting values.
std::shared_ptr<const ctl::Dialect> compileText(const std::string& text,
                                                 const ctl::SettingValues& settings = haasTestSettings()) {
  auto p = ctl::readControllerProfile(text);
  if (!p.ok()) {
    fail("profile: " + p.error().message);
    return nullptr;
  }
  auto d = ctl::compile(p.value(), settings);
  if (!d.ok()) {
    fail("compile: " + d.error().message);
    return nullptr;
  }
  return std::make_shared<const ctl::Dialect>(std::move(d).value());
}

// The shop Haas's setting values (fixtures/hsim/machines/shop_haas_vmc.machine.json; the same as
// engine/sim/controller/controller_test_data.h, which is not a library).
ctl::SettingValues shopHaasSettings() {
  using V = ctl::SettingValue;
  return {
      {"control", V::of(std::string("Haas classic control (CRT, settings 1-118), software 9.24F"))},
      {"power_up_units", V::of(std::string("inch"))},
      {"d_offset_measure", V::of(std::string("diameter"))},
      {"comp_startup", V::of(std::string("type_a"))},
      {"comp_style", V::of(std::string("fanuc"))},
      {"g73_retract", V::of(0.254)},
      {"g83_clearance", V::of(0.254)},
      {"g83_retract_above_r", V::of(0.12954)},
      {"arc_radius_tolerance", V::of(0.002)},
      {"block_delete", V::of(std::string("either"))},
      {"max_subprogram_nesting", V::of(4.0)},
      {"comp_max_non_plane_blocks", V::of(1.0)},
      {"dwell_p_without_decimal", V::unset()},
      {"skip_same_tool_change", V::of(std::string("on"))},
      {"g76_g77_shift", V::of(std::string("x_minus"))},
      {"coordinate_system", V::of(std::string("persistent_through_reset"))},
      {"g154_selects_work_offset", V::unset()},
      {"optional_stop", V::unset()},
      {"g28_cancels_length_offset", V::unset()},
      {"tool_change_xy", V::of(std::string("stay"))},
      {"circular_pocket_path", V::unset()},
      {"g53_ignores_length_offset", V::unset()},
      {"g72_first_hole", V::unset()},
      {"h_must_match_t", V::of(true)},
  };
}

// The shop settings with what the corpus needs to run to its end (the switch on for this run).
ctl::SettingValues corpusSettings() {
  ctl::SettingValues v = shopHaasSettings();
  v["power_up_units"] = ctl::SettingValue::of(std::string("mm"));
  v["block_delete"] = ctl::SettingValue::of(true);
  v["dwell_p_without_decimal"] = ctl::SettingValue::of(std::string("milliseconds"));
  v["circular_pocket_path"] = ctl::SettingValue::of(std::string("semicircle_lead_in"));
  v["g72_first_hole"] = ctl::SettingValue::of(std::string("at_start_point"));
  v["g53_ignores_length_offset"] = ctl::SettingValue::of(true);
  return v;
}

// Options under which every corpus program runs to the end, with `dialect`.
InterpOptions corpusOptions(std::shared_ptr<const ctl::Dialect> dialect) {
  InterpOptions o;
  o.dialect = std::move(dialect);
  o.dOffsets = {{1, 10.0}, {2, 6.0}, {3, 8.0}};
  o.allowMachineCoordinateMoves = true;
  o.subprograms[1000] = ::cam::testing::readDataFile("fixtures/gcode/haas_corpus/O01000.nc");
  return o;
}

std::string num(double v) {
  char buf[40];
  std::snprintf(buf, sizeof buf, "%.17g", v);
  return buf;
}
std::string vec(const Vec3& v) { return num(v.x) + "," + num(v.y) + "," + num(v.z); }

// Everything the consumers read, one line per motion / event / warning. `cycleMap` translates
// relabelled cycle codes back (Motion::cycleCode is the code number).
std::string dump(const Result<InterpResult>& r, const InterpFailure& f, const std::map<int, int>& cycleMap = {}) {
  if (!r.ok()) return std::string("error ") + refusalKindName(f.kind) + ": " + r.error().message + "\n";
  auto cyc = [&](int c) {
    auto it = cycleMap.find(c);
    return std::to_string(it == cycleMap.end() ? c : it->second);
  };
  std::string s = "program " + r.value().programNumber + (r.value().reachedEnd ? " end\n" : "\n");
  for (const Motion& m : r.value().motions)
    s += "M " + std::to_string(static_cast<int>(m.kind)) + " " + m.program + ":" + std::to_string(m.line) + " " +
         vec(m.from) + " > " + vec(m.to) + " c" + vec(m.center) + " ccw" + std::to_string(m.ccw) + " f" + num(m.feed) +
         " t" + std::to_string(m.tool) + " s" + std::to_string(m.spindleOn) + std::to_string(m.spindleDirection) +
         " cyc" + cyc(m.cycleCode) + " pat" + std::to_string(m.patternCode) + " " + m.wcs + " comp" +
         std::to_string(m.cutterComp) + " len" + std::to_string(m.lengthComp) + " h" + std::to_string(m.hRegister) +
         " cool" + std::to_string(m.floodCoolant) + std::to_string(m.throughSpindleCoolant) + " inc" +
         std::to_string(m.incremental) + "\n";
  for (const InterpEvent& e : r.value().events)
    s += "E " + std::to_string(static_cast<int>(e.kind)) + " " + e.program + ":" + std::to_string(e.line) + " @" +
         std::to_string(e.motionIndex) + " t" + std::to_string(e.tool) + " p" + num(e.dwellP) + " s" +
         num(e.dwellSeconds) + " " + e.text + " cyc" + cyc(e.cycleCode) + " dir" + std::to_string(e.spindleDirection) +
         "\n";
  for (const std::string& w : r.value().warnings) s += "W " + w + "\n";
  for (const OffsetChange& c : r.value().offsetChanges) s += "O " + c.target + " " + vec(c.xyz) + "\n";
  return s;
}

std::string run(const std::string& program, const InterpOptions& options, const std::map<int, int>& cycleMap = {}) {
  InterpFailure f;
  auto r = interpret(program, options, &f);
  return dump(r, f, cycleMap);
}

struct Refusal {
  RefusalKind kind = RefusalKind::kNone;
  std::string message;
};
Refusal refusal(const std::string& program, const InterpOptions& options) {
  InterpFailure f;
  auto r = interpret(program, options, &f);
  if (r.ok()) return {};
  return {f.kind, r.error().message};
}

InterpOptions withDialect(std::shared_ptr<const ctl::Dialect> d) {
  InterpOptions o = haasTestOptions();
  o.dialect = std::move(d);
  return o;
}

const char* const kCorpus[] = {
    "O00101_profile_g41.nc", "O00102_local_sub_drill.nc",   "O00103_main_m98.nc",         "O00104_pocket_arc_corners.nc",
    "O00105_bolt_patterns.nc", "O00106_boring_g76_g77.nc", "O00107_circular_pocket_g13.nc", "O00108_peck_ijk_dwell.nc",
};

}  // namespace

CAM_TEST(DialectDispatch, EmbeddedProfileIsTheFile) {
  const auto& embedded = haasClassicProfile();
  CAM_ASSERT(embedded.ok());
  auto file = ctl::readControllerProfile(haasText());
  CAM_ASSERT(file.ok());
  CAM_EXPECT(embedded.value() == file.value());
  CAM_EXPECT(embedded.value().id == "haas-classic-mill-9x");
  CAM_EXPECT(&haasClassicProfile() == &embedded);  // read once
}

CAM_TEST(DialectDispatch, NoDialectIsRefused) {
  // No built-in dialect and no setting defaults: nothing runs, at the first block.
  const Refusal r = refusal("\n(header)\nG0 X0.\nM30\n", InterpOptions{});
  CAM_EXPECT(r.kind == RefusalKind::kNeedsMachineSetting);
  CAM_EXPECT(r.message == "line 2: no controller profile: the control's codes and settings are not known (cannot verify)");
  CAM_EXPECT(!blockDeleteSwitch(InterpOptions{}).has_value());
}

CAM_TEST(DialectDispatch, CorpusIdenticalWithTheFileDialectAndShopSettings) {
  auto file = compileText(haasText(), corpusSettings());
  CAM_ASSERT(file != nullptr);
  auto embedded = ctl::compile(haasClassicProfile().value(), corpusSettings());
  CAM_ASSERT(embedded.ok());
  const InterpOptions a0 = corpusOptions(std::make_shared<const ctl::Dialect>(embedded.value()));
  const InterpOptions b0 = corpusOptions(file);
  for (const char* name : kCorpus) {
    const std::string prog = ::cam::testing::readDataFile(std::string("fixtures/gcode/haas_corpus/") + name);
    CAM_ASSERT(!prog.empty());
    const std::string a = run(prog, a0), b = run(prog, b0);
    CAM_EXPECT(a == b);
    // Every corpus program runs to its end under these settings.
    if (!contains(a, " end\n")) fail(std::string(name) + " did not run to its end: " + a.substr(0, 300));
    if (a != b) fail(std::string(name) + ":\n" + a + "---\n" + b);
  }
}

CAM_TEST(DialectDispatch, SettingsComeFromTheDialect) {
  const std::string peck = "G90 G0 X0. Y0. Z10.\nG99 G83 Z-6. R2. Q3. F100.\nG80\nM30\n";
  auto zOf = [](const Result<InterpResult>& r) {
    std::vector<double> z;
    for (const Motion& m : r.value().motions) z.push_back(m.to.z);
    return z;
  };
  // G83 re-approach clearance and retract above R: the motions follow the values.
  auto a = interpret(peck, haasTestOptions({{"g83_clearance", setting(1.0)}, {"g83_retract_above_r", setting(0.0)}}));
  auto b = interpret(peck, haasTestOptions({{"g83_clearance", setting(0.5)}, {"g83_retract_above_r", setting(1.0)}}));
  CAM_ASSERT(a.ok() && b.ok());
  const std::vector<double> za = zOf(a), zb = zOf(b);
  CAM_EXPECT(std::find(za.begin(), za.end(), -1.0 + 1.0) != za.end());  // back down to 1 above the last depth
  CAM_EXPECT(std::find(zb.begin(), zb.end(), -1.0 + 0.5) != zb.end());
  CAM_EXPECT(std::find(zb.begin(), zb.end(), 2.0 + 1.0) != zb.end());   // retract 1 above R
  // Arc tolerance.
  const std::string arc = "G90 G0 X10. Y0. Z0.\nG3 X0. Y10.01 I-10. J0. F100.\nM30\n";
  CAM_EXPECT(!interpret(arc, haasTestOptions()).ok());
  CAM_EXPECT(interpret(arc, haasTestOptions({{"arc_radius_tolerance", setting(0.02)}})).ok());
  // Units at power-up: an inch control reads X1. as 25.4 mm.
  auto inch = interpret("G0 X1. Y0. Z0.\nM30\n", haasTestOptions({{"power_up_units", setting("inch")}}));
  CAM_ASSERT(inch.ok());
  CAM_EXPECT(std::fabs(inch.value().motions[0].to.x - 25.4) < 1e-12);
  // Nesting limit (M97 calling itself through labels).
  const std::string nest = "M97 P10\nM30\nN10 M97 P20\nM99\nN20 M97 P30\nM99\nN30 M99\n";
  CAM_EXPECT(interpret(nest, haasTestOptions({{"max_subprogram_nesting", setting(3)}})).ok());
  const Refusal two = refusal(nest, haasTestOptions({{"max_subprogram_nesting", setting(2)}}));
  CAM_EXPECT(two.kind == RefusalKind::kSubprogramFlow && contains(two.message, "nesting deeper than 2 levels"));
  // Block delete switch: on skips, off runs, "either" refuses the line.
  const std::string slash = "G0 X1. Y0. Z0.\n/G0 X5.\nM30\n";
  auto on = interpret(slash, haasTestOptions({{"block_delete", setting(true)}}));
  auto off = interpret(slash, haasTestOptions({{"block_delete", setting(false)}}));
  CAM_ASSERT(on.ok() && off.ok());
  CAM_EXPECT(on.value().motions.size() == 1 && off.value().motions.size() == 2);
  CAM_EXPECT(blockDeleteSwitch(haasTestOptions({{"block_delete", setting(false)}})) == false);
  const Refusal either = refusal(slash, haasTestOptions({{"block_delete", setting("either")}}));
  CAM_EXPECT(either.kind == RefusalKind::kNeedsMachineSetting);
  CAM_EXPECT(either.message == "line 2: block delete line ('/'): the block delete switch position is not set (cannot verify)");
  CAM_EXPECT(interpret("G0 X1.\nM30\n", haasTestOptions({{"block_delete", setting("either")}})).ok());
  // Comp: style yasnac is not modelled; the message names the profile's labels.
  InterpOptions comp = haasTestOptions({{"d_offset_measure", setting("radius")}, {"comp_startup", setting("type_a")},
                                        {"comp_style", setting("yasnac")}});
  comp.dOffsets = {{1, 5.0}};
  const Refusal yasnac = refusal("G0 X0. Y-5. Z0.\nG41 D1 G1 X0. Y0. F100.\n", comp);
  CAM_EXPECT(yasnac.message == "line 2: cutter compensation needs the start-up type (Setting 43) and Fanuc-style "
                               "compensation (Setting 58) in the machine profile");
  // A relabelled setting: the message follows the profile's label.
  auto relabelled = compileText(edit(haasText(), "\"label\": \"Setting 40\"", "\"label\": \"Parameter 5001\""),
                                haasTestSettings());
  CAM_ASSERT(relabelled != nullptr);
  InterpOptions noMeasure = withDialect(relabelled);
  noMeasure.dOffsets = {{1, 5.0}};
  CAM_EXPECT(refusal("G0 X0. Y-5. Z0.\nG41 D1 G1 X0. Y0. F100.\n", noMeasure).message ==
             "line 2: cutter compensation needs the D-register measure (Parameter 5001: radius or diameter) in the "
             "machine profile");
  // An unset setting behind a parameter the profile does not mark as needing one: named by setting.
  auto nestUnset = compileText(edit(haasText(), "\"max_subprogram_nesting\": {\"type\": \"integer\"",
                                    "\"max_subprogram_nesting\": {\"type\": \"integer\", \"unset\": true"),
                               [] {
                                 auto v = haasTestSettings();
                                 v["max_subprogram_nesting"] = unsetSetting();
                                 return v;
                               }());
  CAM_ASSERT(nestUnset != nullptr);
  const Refusal unsetNest = refusal("M97 P10\nM30\nN10 M99\n", withDialect(nestUnset));
  CAM_EXPECT(unsetNest.kind == RefusalKind::kNeedsMachineSetting);
  CAM_EXPECT(unsetNest.message == "line 1: M97: machine setting max_subprogram_nesting is unset (cannot verify)");
}

CAM_TEST(DialectDispatch, RelabelledCodesGiveTheSameMotionsAndEvents) {
  std::string text = haasText();
  text = edit(text, "\"G0\": {", "\"G100\": {");
  text = edit(text, "\"motion\": \"G0\"", "\"motion\": \"G100\"");
  text = edit(text, "\"G80 G0\"", "\"G80 G100\"");
  text = edit(text, "\"G81\": {", "\"G181\": {");
  text = edit(text, "\"G83\": {", "\"G183\": {");
  text = edit(text, "\"M6\": {", "\"M106\": {");
  text = edit(text, "\"M8\": {", "\"M108\": {");
  auto relabelled = compileText(text);
  CAM_ASSERT(relabelled != nullptr);
  const std::string haasProgram =
      "O1234\nT1 M06\nS1000 M03\nM08\nG00 G90 G54 X0. Y0. Z10.\nG43 H1 Z5.\nG81 X10. Y10. Z-5. R1. F100.\n"
      "G83 X20. Y10. Z-10. R1. Q2. F100.\nG80 G00 Z20.\nX0. Y0.\nM30\n";
  const std::string relabelledProgram =
      "O1234\nT1 M106\nS1000 M03\nM108\nG100 G90 G54 X0. Y0. Z10.\nG43 H1 Z5.\nG181 X10. Y10. Z-5. R1. F100.\n"
      "G183 X20. Y10. Z-10. R1. Q2. F100.\nG80 G100 Z20.\nX0. Y0.\nM30\n";
  const std::string a = run(haasProgram, haasTestOptions());
  const std::string b = run(relabelledProgram, withDialect(relabelled), {{181, 81}, {183, 83}});
  CAM_EXPECT(a == b);
  if (a != b) fail(a + "---\n" + b);
  CAM_EXPECT(contains(a, " end\n"));
  CAM_EXPECT(contains(a, "cyc81") && contains(a, "cyc83"));
  // The relabelled cycles report their own code numbers.
  CAM_EXPECT(contains(run(relabelledProgram, withDialect(relabelled)), "cyc183"));
  // The Haas numbers mean nothing to the relabelled profile.
  const Refusal g81 = refusal("G81 X0. Y0. Z-1. R1. F100.\n", withDialect(relabelled));
  CAM_EXPECT(g81.kind == RefusalKind::kUnsupportedCode && g81.message == "line 1: unsupported G code G81");
  const Refusal m6 = refusal("T1 M06\n", withDialect(relabelled));
  CAM_EXPECT(m6.kind == RefusalKind::kUnsupportedCode && m6.message == "line 1: unsupported M code M6");
  const Refusal g0 = refusal("G00 X0.\n", withDialect(relabelled));
  CAM_EXPECT(g0.message == "line 1: unsupported G code G0");
}

CAM_TEST(DialectDispatch, PowerUpModesComeFromTheProfile) {
  // Power-up G91 / G99 / G55: the first move is incremental from an unknown position, the cycle
  // returns to R, the work offset is G55.
  std::string text = haasText();
  text = edit(text, "\"distance\": \"G90\"", "\"distance\": \"G91\"");
  text = edit(text, "\"cycle_return\": \"G98\"", "\"cycle_return\": \"G99\"");
  text = edit(text, "\"work_offset\": \"G54\"", "\"work_offset\": \"G55\"");
  text = edit(text, "\"plane\": \"G17\"", "\"plane\": \"G18\"");
  auto d = compileText(text);
  CAM_ASSERT(d != nullptr);
  InterpFailure f;
  auto r = interpret("G00 X1. Y2. Z3.\nM30\n", withDialect(d), &f);
  CAM_ASSERT(r.ok());
  CAM_ASSERT(r.value().motions.size() == 1);
  const Motion& m = r.value().motions[0];
  CAM_EXPECT(m.incremental && m.wcs == "G55");
  CAM_EXPECT(std::isnan(m.to.x) && std::isnan(m.to.y) && std::isnan(m.to.z));  // G91 from an unknown position
  // G18 at power-up: a canned cycle is refused outside G17.
  const Refusal cycle = refusal("G90 G00 X0. Y0. Z10.\nG81 X1. Y1. Z-1. R1. F100.\n", withDialect(d));
  CAM_EXPECT(cycle.message == "line 2: canned cycles outside G17 (cannot verify)");
  // G99 at power-up: the drill retracts to R, not to the initial level.
  auto g17 = compileText(edit(edit(haasText(), "\"cycle_return\": \"G98\"", "\"cycle_return\": \"G99\""),
                                         "\"work_offset\": \"G54\"", "\"work_offset\": \"G55\""));
  CAM_ASSERT(g17 != nullptr);
  auto drill = interpret("G00 X0. Y0. Z10.\nG81 X1. Y1. Z-1. R2. F100.\nM30\n", withDialect(g17));
  CAM_ASSERT(drill.ok());
  CAM_EXPECT(std::fabs(drill.value().motions.back().to.z - 2.0) < 1e-12);
}

CAM_TEST(DialectDispatch, K1SkeletonRefusesEveryProgramAtItsFirstBlock) {
  auto k1 = compileText(::cam::testing::readDataFile("controllers/infimaker_k1.controller.json"), {});
  CAM_ASSERT(k1 != nullptr);
  const Refusal r = refusal("\n  \n(comment)\nG0 X0.\nM30\n", withDialect(k1));
  CAM_EXPECT(r.kind == RefusalKind::kCannotVerify);
  CAM_EXPECT(contains(r.message, "line 3: power-up modes not set in controller profile 'infimaker-k1-unknown': motion,"));
  CAM_EXPECT(contains(r.message, "(cannot verify)"));
  // An empty program too.
  CAM_EXPECT(refusal("", withDialect(k1)).kind == RefusalKind::kCannotVerify);
}

CAM_TEST(DialectDispatch, UnsetBehaviourAndParametersAreRefused) {
  auto unsetG18 = compileText(edit(haasText(), "\"G18\": {\"behaviour\": \"plane.xz\"}",
                                              "\"G18\": {\"behaviour\": \"unset\"}"));
  CAM_ASSERT(unsetG18 != nullptr);
  const Refusal g18 = refusal("G18\n", withDialect(unsetG18));
  CAM_EXPECT(g18.kind == RefusalKind::kUnsupportedCode);
  CAM_EXPECT(g18.message == "line 1: G18: controller profile 'haas-classic-mill-9x' lists it, but its meaning is not "
                            "confirmed (behaviour unset; cannot verify)");

  // A G code with a behaviour that acts in the M-code slot: not modelled.
  auto wrongSlot = compileText(edit(haasText(), "\"G18\": {\"behaviour\": \"plane.xz\"}",
                                               "\"G18\": {\"behaviour\": \"spindle.cw\"}"));
  CAM_ASSERT(wrongSlot != nullptr);
  const Refusal slot = refusal("G18\n", withDialect(wrongSlot));
  CAM_EXPECT(slot.kind == RefusalKind::kUnsupportedCode);
  CAM_EXPECT(slot.message == "line 1: unsupported G code G18 (behaviour 'spindle.cw' is not modelled for this code; "
                             "cannot verify)");

  // A canned cycle block without X/Y drills only when the profile says so.
  auto noXY = compileText(edit(haasText(), "\"G81\": {\"behaviour\": \"cycle.drill\", \"block_without_xy\": \"drills\"}",
                                          "\"G81\": {\"behaviour\": \"cycle.drill\", \"block_without_xy\": \"unset\"}"));
  CAM_ASSERT(noXY != nullptr);
  const std::string start = "G00 X5. Y5. Z10.\n";
  const Refusal drill = refusal(start + "G81 Z-1. R1. F100.\n", withDialect(noXY));
  CAM_EXPECT(drill.kind == RefusalKind::kCannotVerify);
  CAM_EXPECT(drill.message == "line 2: G81: parameter 'block_without_xy' is unset in controller profile "
                              "'haas-classic-mill-9x' (cannot verify)");
  CAM_EXPECT(interpret(start + "G81 X6. Y5. Z-1. R1. F100.\nM30\n", withDialect(noXY)).ok());
  CAM_EXPECT(interpret(start + "G81 Z-1. R1. F100.\nM30\n", haasTestOptions()).ok());  // the Haas profile: drills
}

CAM_TEST(DialectDispatch, LexicalRulesComeFromTheProfile) {
  // Unset comments: no program runs.
  auto noComments = compileText(
      edit(haasText(), "\"comments\": [\"parentheses\", \"semicolon_to_end\"]", "\"comments\": \"unset\""));
  CAM_ASSERT(noComments != nullptr);
  const Refusal unsetLexical = refusal("G0 X0.\n", withDialect(noComments));
  CAM_EXPECT(unsetLexical.kind == RefusalKind::kCannotVerify);
  CAM_EXPECT(unsetLexical.message ==
             "line 1: lexical rules not set in controller profile 'haas-classic-mill-9x': comments (cannot verify)");
  // Parentheses only: a ';' remark is not a comment.
  auto parens = compileText(
      edit(haasText(), "\"comments\": [\"parentheses\", \"semicolon_to_end\"]", "\"comments\": [\"parentheses\"]"));
  CAM_ASSERT(parens != nullptr);
  CAM_EXPECT(interpret("G0 X0. ; rapid\nM30\n", haasTestOptions()).ok());
  const Refusal semicolon = refusal("G0 X0. ; rapid\nM30\n", withDialect(parens));
  CAM_EXPECT(semicolon.kind == RefusalKind::kUnsupportedWord && semicolon.message == "line 1: unsupported word ';'");
  // Letters: without H in the profile, an H word is unreadable.
  auto noH = compileText(edit(haasText(), "\"letters\": \"GMNOTSFHDLXYZIJKRQP\"", "\"letters\": \"GMNOTSFDLXYZIJKRQP\""));
  CAM_ASSERT(noH != nullptr);
  CAM_EXPECT(refusal("G43 H1 Z5.\n", withDialect(noH)).message == "line 1: unsupported word 'H'");
  // Decimal-point rule: only the profile's length letters.
  auto rLength = compileText(edit(haasText(), "\"length_letters\": \"XYZIJKRQ\"", "\"length_letters\": \"XYZIJKQ\""));
  CAM_ASSERT(rLength != nullptr);
  CAM_EXPECT(contains(refusal("G0 X1\n", withDialect(rLength)).message, "X1: number without a decimal point"));
  CAM_EXPECT(contains(refusal("G2 X1. Y0. R1\n", haasTestOptions()).message, "R1: number without a decimal point"));
  CAM_EXPECT(!contains(refusal("G2 X1. Y0. R1\n", withDialect(rLength)).message, "decimal point"));
  // Group conflict exceptions: without them "G80 G00" is two codes of one modal group.
  auto noExceptions = compileText(
      edit(haasText(), "\"group_conflict_exceptions\": [\"G80 G0\", \"G80 G1\"]", "\"group_conflict_exceptions\": [\"G80 G1\"]"));
  CAM_ASSERT(noExceptions != nullptr);
  CAM_EXPECT(interpret("G80 G00 X0.\nM30\n", haasTestOptions()).ok());
  CAM_EXPECT(refusal("G80 G00 X0.\n", withDialect(noExceptions)).message ==
             "line 1: G80 and G0 are in the same modal group in one block (cannot verify)");
  CAM_EXPECT(interpret("G80 G01 X0. F100.\nM30\n", withDialect(noExceptions)).ok());
  // Serial output keyword: the profile's.
  auto print = compileText(edit(haasText(), "\"serial_output_keyword\": \"DPRNT\"", "\"serial_output_keyword\": \"PRINT\""));
  CAM_ASSERT(print != nullptr);
  auto printed = interpret("PRINT[HELLO]\nM30\n", withDialect(print));
  CAM_ASSERT(printed.ok());
  CAM_EXPECT(printed.value().events.size() == 1 && printed.value().events[0].text ==
                                                       "PRINT[HELLO] accepted: serial output only, no motion");
  CAM_EXPECT(!interpret("DPRNT[HELLO]\nM30\n", withDialect(print)).ok());
}

CAM_TEST(DialectDispatch, CodeParametersComeFromTheProfile) {
  // Coolant event text and which coolant an off code stops.
  std::string text = haasText();
  text = edit(text, "\"M9\": {\"behaviour\": \"coolant.flood_off\", \"event_text\": \"M09\", \"off_stops\": [\"flood\"]",
              "\"M9\": {\"behaviour\": \"coolant.flood_off\", \"event_text\": \"COOLANT OFF\", \"off_stops\": [\"flood\", \"through_spindle\"]");
  // A left-hand G84 and a counter-clockwise G2.
  text = edit(text, "\"G84\": {\"behaviour\": \"cycle.tap_rigid\", \"block_without_xy\": \"drills\", \"hand\": \"right\"}",
              "\"G84\": {\"behaviour\": \"cycle.tap_rigid\", \"block_without_xy\": \"drills\", \"hand\": \"left\"}");
  text = edit(text, "\"G2\": {\"behaviour\": \"motion.arc\", \"direction\": \"cw\"",
              "\"G2\": {\"behaviour\": \"motion.arc\", \"direction\": \"ccw\"");
  auto d = compileText(text);
  CAM_ASSERT(d != nullptr);
  auto r = interpret("M88\nM09\nG00 X10. Y0. Z5.\nG02 X0. Y10. I-10. J0. F100.\nS500 M04\nG84 X0. Y0. Z-5. R1. F50.\nM30\n",
                     withDialect(d));
  CAM_ASSERT(r.ok());
  const InterpResult& v = r.value();
  CAM_ASSERT(v.events.size() >= 2);
  CAM_EXPECT(v.events[0].text == "M88" && v.events[1].text == "COOLANT OFF");
  CAM_EXPECT(!v.motions[1].throughSpindleCoolant);  // the edited M9 stops it too
  CAM_EXPECT(v.motions[1].kind == MotionKind::kArc && v.motions[1].ccw);
  // Left-hand tap: the cycle runs the spindle M04-wise in (no reversal at the start, since M04 runs).
  int reversals = 0;
  for (const InterpEvent& e : v.events)
    if (e.kind == EventKind::kSpindleReverse) ++reversals;
  CAM_EXPECT(reversals == 2);
  for (const Motion& m : v.motions)
    if (m.fromCycle && m.kind == MotionKind::kLinear && m.to.z < 0) CAM_EXPECT(m.spindleDirection == -1);
}

CAM_TEST(DialectDispatch, RegistersAndRangesComeFromTheProfile) {
  std::string text = haasText();
  text = edit(text, "\"G103\": {\"behaviour\": \"lookahead.limit\", \"p_range\": [0, 15]}",
              "\"G103\": {\"behaviour\": \"lookahead.limit\", \"p_range\": [0, 7]}");
  text = edit(text, "\"G187\": {\"behaviour\": \"smoothing.note\", \"p_range\": [1, 3]}",
              "\"G187\": {\"behaviour\": \"smoothing.note\", \"p_range\": [1, 2]}");
  text = edit(text, "\"G110-G129\": {\"behaviour\": \"wcs.alias_range\", \"register\": \"G154 P{n}\", \"n_from\": 1}",
              "\"G110-G129\": {\"behaviour\": \"wcs.alias_range\", \"register\": \"G154 P{n}\", \"n_from\": 21}");
  auto d = compileText(text);
  CAM_ASSERT(d != nullptr);
  CAM_EXPECT(refusal("G103 P10\n", withDialect(d)).message == "line 1: G103 needs P0..P7");
  CAM_EXPECT(refusal("G103 P16\n", haasTestOptions()).message == "line 1: G103 needs P0..P15");
  CAM_EXPECT(refusal("G187 P3\n", withDialect(d)).message == "line 1: G187 is modelled only with P1 or P2 (cannot verify)");
  CAM_EXPECT(refusal("G187 P4\n", haasTestOptions()).message ==
             "line 1: G187 is modelled only with P1, P2 or P3 (cannot verify)");
  auto alias = interpret("G112 G00 X0. Y0. Z1.\nM30\n", withDialect(d));
  CAM_ASSERT(alias.ok());
  CAM_EXPECT(alias.value().motions[0].wcs == "G154 P23");
  CAM_EXPECT(interpret("G112 G00 X0. Y0. Z1.\nM30\n", haasTestOptions()).value().motions[0].wcs == "G154 P3");
}
