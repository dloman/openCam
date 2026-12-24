// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
//
// compile(profile, settings): the Haas profile with the shop's setting values gives the code
// table, groups, parameters, labels, registers and alarms of RFC 0011 section 4; setting values
// are checked against the declarations; "unset" resolves to unset; the K1 skeleton compiles to an
// all-unset dialect; capabilities.cycles is checked as a subset (decision 3).
#include "engine/sim/controller/dialect.h"

#include "engine/sim/controller/controller_test_data.h"
#include "engine/testing/cam_test.h"

using namespace cam;
using namespace cam::sim::controller;
using PK = ParamValue::Kind;

namespace {

void fail(const std::string& m) { ::cam::testing::reportFailure(__FILE__, __LINE__, m); }

ControllerProfile haas() {
  auto p = readControllerProfile(testdata::haasText());
  if (!p.ok()) fail(p.error().message);
  return p.ok() ? p.value() : ControllerProfile{};
}

Dialect haasDialect() {
  auto d = compile(haas(), testdata::shopHaasSettings());
  if (!d.ok()) fail(d.error().message);
  return d.ok() ? d.value() : Dialect{};
}

void settingRefused(const std::string& key, const SettingValue& v, const std::string& part) {
  SettingValues s = testdata::shopHaasSettings();
  s[key] = v;
  auto d = compile(haas(), s);
  if (d.ok()) {
    fail(key + ": accepted");
    return;
  }
  if (d.error().message.find("controller_settings." + key) == std::string::npos ||
      d.error().message.find(part) == std::string::npos)
    fail(key + ": " + d.error().message);
}

}  // namespace

CAM_TEST(Dialect, HaasCodeTable) {
  const Dialect d = haasDialect();
  CAM_EXPECT(d.id == "haas-classic-mill-9x");
  const DialectCode* g43 = d.find('G', 43);
  CAM_ASSERT(g43 != nullptr);
  CAM_EXPECT(g43->behaviour == "length.positive" && g43->group == "length" && g43->words == "H");
  CAM_EXPECT(d.find('G', 43.4)->behaviour == "refuse");
  CAM_EXPECT(d.find('G', 43.4)->params.at("applies").value.text == "rotary_machines");
  CAM_EXPECT(d.find('G', 44)->group == "length");  // a refused code keeps its modal group
  CAM_EXPECT(d.find('G', 87)->group == "motion");
  CAM_EXPECT(d.find('G', 43.3) == nullptr);
  CAM_EXPECT(d.find('G', 150) == nullptr);
  CAM_EXPECT(d.find('M', 6)->behaviour == "tool.change");
  CAM_EXPECT(d.find('M', 6.5) == nullptr);
  CAM_EXPECT(d.find('G', 4)->nonModal && !d.find('G', 1)->nonModal);
  CAM_EXPECT(d.find('G', 81)->group == "motion" && d.find('G', 98)->group == "cycle_return");
  // The alias range: G112 selects "G154 P3".
  const DialectCode* g112 = d.find('G', 112);
  CAM_ASSERT(g112 != nullptr);
  CAM_EXPECT(g112->code == "G112" && g112->key == "G110-G129" && g112->aliasRegister == "G154 P3");
  CAM_EXPECT(d.find('G', 129)->aliasRegister == "G154 P20");
  CAM_EXPECT(d.find('G', 130) == nullptr);
  CAM_EXPECT(d.cycleCodes() == (std::vector<std::string>{"G73", "G74", "G76", "G77", "G81", "G82", "G83", "G84", "G85",
                                                         "G86", "G89"}));
}

CAM_TEST(Dialect, HaasParametersResolveWithLabels) {
  const Dialect d = haasDialect();
  const Resolved& measure = d.find('G', 41)->params.at("d_measure");
  CAM_EXPECT(measure.value.kind == PK::kText && measure.value.text == "diameter");
  CAM_EXPECT(measure.setting == "d_offset_measure" && measure.label == "Setting 40");
  const Resolved& tol = d.find('G', 2)->params.at("tolerance");
  CAM_EXPECT(tol.value.kind == PK::kNumber && tol.value.number == 0.002 && tol.label.empty());
  CAM_EXPECT(d.find('G', 2)->params.at("direction").value.text == "cw");
  CAM_EXPECT(d.find('G', 2)->params.at("direction").setting.empty());
  // A setting the machine leaves "unset" resolves to unset, still naming the setting and label.
  const Resolved& g154 = d.find('G', 154)->params.at("enabled");
  CAM_EXPECT(g154.unset() && g154.setting == "g154_selects_work_offset");
  CAM_EXPECT(d.find('M', 6)->params.at("skip_same_tool").label == "Setting 49");
  CAM_EXPECT(d.find('G', 72)->params.at("first_hole").unset());  // a literal "unset"
  CAM_EXPECT(d.find('M', 9)->params.at("event_text").value.text == "M09");
  CAM_EXPECT(d.lexical.at("block_delete_switch").value.text == "either");
  CAM_EXPECT(d.lexical.at("letters").value.text == "GMNOTSFHDLXYZIJKRQP");
  CAM_EXPECT(d.powerUp.at("units").value.text == "inch" && d.powerUp.at("units").label == "Setting 9");
  CAM_EXPECT(d.powerUpBehaviours.at("plane") == "plane.xy");
  CAM_EXPECT(d.powerUpBehaviours.at("motion") == "motion.rapid");
  CAM_EXPECT(d.powerUp.at("work_offset").value.text == "G54");
  CAM_EXPECT(d.hRegisters.value.lo == 1 && d.hRegisters.value.hi == 200);
  CAM_EXPECT(d.workOffsets.size() == 105 && d.workOffsets[6] == "G154 P1");
  CAM_ASSERT(d.alarms.size() == 1);
  CAM_EXPECT(d.alarms[0].rule == "h_must_match_t" && d.alarms[0].label == "Setting 15");
  CAM_EXPECT(d.alarms[0].state == SettingValue::of(true));
  CAM_EXPECT(!d.alarms[0].number && !d.alarms[0].text);
}

CAM_TEST(Dialect, SettingValuesAreChecked) {
  {
    SettingValues s = testdata::shopHaasSettings();
    s.erase("comp_style");
    auto d = compile(haas(), s);
    CAM_EXPECT(!d.ok() && d.error().message.find("controller_settings.comp_style: missing") != std::string::npos);
  }
  {
    SettingValues s = testdata::shopHaasSettings();
    s["g84_spindle"] = SettingValue::of(true);
    auto d = compile(haas(), s);
    CAM_EXPECT(!d.ok() && d.error().message.find("controller_settings.g84_spindle: unknown key") != std::string::npos);
  }
  settingRefused("comp_style", SettingValue::of(std::string("haas")), "not one of: fanuc, yasnac, unset");
  settingRefused("power_up_units", SettingValue::unset(), "\"unset\" is not allowed");
  settingRefused("g73_retract", SettingValue::of(0.0), "must be > 0");
  settingRefused("g73_retract", SettingValue::of(51.0), "must be <= 50");
  settingRefused("max_subprogram_nesting", SettingValue::of(2.5), "expected an integer");
  settingRefused("block_delete", SettingValue::of(std::string("sometimes")), "expected true, false or \"either\"");
  settingRefused("g28_cancels_length_offset", SettingValue::of(std::string("yes")), "expected true or false");
  settingRefused("control", SettingValue::of(1.0), "expected text");
  // The same inputs give the same dialect.
  CAM_EXPECT(haasDialect() == haasDialect());
}

CAM_TEST(Dialect, K1SkeletonCompilesToUnset) {
  auto p = readControllerProfile(testdata::k1Text());
  CAM_ASSERT(p.ok());
  auto d = compile(p.value(), {});
  CAM_ASSERT(d.ok());
  CAM_EXPECT(d.value().placeholder);
  CAM_EXPECT(d.value().gCodes.size() == 11 && d.value().mCodes.size() == 4);
  for (const auto& [x, c] : d.value().gCodes) CAM_EXPECT(c.behaviour == "unset" && c.group.empty());
  for (const auto& [k, r] : d.value().powerUp) CAM_EXPECT(r.unset());
  for (const auto& [k, r] : d.value().lexical) CAM_EXPECT(r.unset());
  CAM_EXPECT(d.value().workOffsetsUnset && d.value().workOffsets.empty());
  CAM_EXPECT(d.value().cycleCodes().empty());
  // A K1 machine file cannot give settings the profile does not declare.
  auto extra = compile(p.value(), {{"block_delete", SettingValue::of(true)}});
  CAM_EXPECT(!extra.ok());
}

CAM_TEST(Dialect, PostCyclesMustBeASubset) {
  const Dialect d = haasDialect();
  CAM_EXPECT(checkPostCycles(d, {"G73", "G81", "G82", "G83", "G84", "G85"}).ok());
  auto st = checkPostCycles(d, {"G81", "G150"});
  CAM_EXPECT(!st.ok() && st.error().message.find("capabilities.cycles[1]: G150") != std::string::npos);
  CAM_EXPECT(!checkPostCycles(d, {"G98"}).ok());  // a return level is not a cycle
  CAM_EXPECT(!checkPostCycles(d, {"G87"}).ok());  // refused codes are not cycles hsim simulates
  auto p = readControllerProfile(testdata::k1Text());
  CAM_ASSERT(p.ok());
  CAM_EXPECT(!checkPostCycles(compile(p.value(), {}).value(), {"G81"}).ok());
}
