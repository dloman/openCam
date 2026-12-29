// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
//
// hsim.controller/1 reader and writer: the shipped profiles read and write back byte-identical; a
// profile built in memory survives write/read; every validation rule of controller_profile.h
// refuses with a message that names the field.
#include <cstdlib>
#include <set>
#include <fstream>
#include <string>

#include "engine/sim/controller/behaviour_catalogue.h"
#include "engine/sim/controller/controller_profile.h"
#include "engine/sim/controller/controller_test_data.h"
#include "engine/testing/cam_test.h"

using namespace cam;
using namespace cam::sim::controller;

namespace {

void fail(const std::string& m) { ::cam::testing::reportFailure(__FILE__, __LINE__, m); }

// A small valid profile; tests edit it with replace().
const std::string kSmall = R"({
  "schema": "hsim.controller/1",
  "id": "small-test",
  "name": "small test control",
  "placeholder": false,
  "sources": [],
  "lexical": {
    "comments": ["parentheses"],
    "program_delimiter": "percent_line",
    "block_delete": "leading_slash",
    "block_delete_switch": {"setting": "block_delete"},
    "letters": "GMNXYZF",
    "rotary_letters": "none",
    "length_letters": "XYZ",
    "length_word_without_decimal": "refuse",
    "rotary_word_without_decimal": "unset",
    "m_codes_per_block": 1,
    "m_code_timing": "after_motion",
    "group_conflict": "refuse",
    "group_conflict_exceptions": ["G80 G0"],
    "serial_output_keyword": "unset",
    "serial_output_form": "unset",
    "feed_word_without_decimal": "unset",
    "feed_word_without_decimal_label": "unset"
  },
  "power_up": {
    "motion": "G0",
    "plane": "unset",
    "distance": "unset",
    "feed_mode": "unset",
    "cycle_return": "unset",
    "comp": "unset",
    "length": "unset",
    "work_offset": "W1",
    "units": "mm"
  },
  "registers": {
    "h": [1, 20],
    "d": "unset",
    "t": [1, 99],
    "work_offsets": ["W1", {"pattern": "X{n}", "range": [1, 3]}]
  },
  "settings": {
    "block_delete": {"type": "switch", "label": "BD"},
    "tol": {"type": "length", "min": 0, "min_exclusive": true, "max": 1, "label": "P12"}
  },
  "codes": {
    "G0": {"behaviour": "motion.rapid"},
    "G2": {"behaviour": "motion.arc", "direction": "cw", "tolerance": {"setting": "tol"}},
    "G43.4": {"behaviour": "refuse", "reason": "no TCPC", "applies": "rotary_machines"},
    "G54": {"behaviour": "wcs.select", "register": "W1"},
    "G80": {"behaviour": "motion.cycle_cancel"},
    "G110-G112": {"behaviour": "wcs.alias_range", "register": "X{n}", "n_from": 1},
    "M6": {"behaviour": "unset", "note": "not confirmed"}
  }
}
)";

std::string replace(std::string s, const std::string& from, const std::string& to) {
  const std::size_t p = s.find(from);
  if (p == std::string::npos) {
    fail("test edit: '" + from + "' not found");
    return s;
  }
  return s.replace(p, from.size(), to);
}

// The edit must be refused with a message that contains every `parts` entry.
void refused(const std::string& text, const std::vector<std::string>& parts, ErrorCode code = ErrorCode::kInvalidArgument,
             bool checkCode = false) {
  auto r = readControllerProfile(text);
  if (r.ok()) {
    fail("accepted, expected an error containing '" + parts.front() + "'");
    return;
  }
  for (const std::string& p : parts)
    if (r.error().message.find(p) == std::string::npos) fail("error '" + r.error().message + "' lacks '" + p + "'");
  if (r.error().message.rfind("controller: ", 0) != 0) fail("error does not start with 'controller: ': " + r.error().message);
  if (checkCode && r.error().code != code) fail("wrong error code for: " + r.error().message);
}

void checkRoundTrip(const std::string& name, const std::string& text) {
  auto p = readControllerProfile(text);
  if (!p.ok()) {
    fail(name + ": " + p.error().message);
    return;
  }
  const std::string out = writeControllerProfile(p.value());
  if (out == text) return;
  std::string where;
  if (const char* dir = std::getenv("TEST_UNDECLARED_OUTPUTS_DIR")) {
    std::ofstream(std::string(dir) + "/" + name, std::ios::binary) << out;
    where = " (written to the test outputs)";
  }
  std::size_t i = 0;
  while (i < out.size() && i < text.size() && out[i] == text[i]) ++i;
  fail(name + ": the writer's canonical text differs at byte " + std::to_string(i) + where + ": ..." +
       out.substr(i, 80));
}

}  // namespace

CAM_TEST(ControllerProfile, ShippedProfilesRoundTripByteIdentical) {
  checkRoundTrip("haas_classic.controller.json", testdata::haasText());
  checkRoundTrip("infimaker_k1.controller.json", testdata::k1Text());
}

CAM_TEST(ControllerProfile, SmallProfileReadsAndRoundTrips) {
  auto p = readControllerProfile(kSmall);
  if (!p.ok()) fail(p.error().message);
  CAM_ASSERT(p.ok());
  CAM_EXPECT(p.value().id == "small-test");
  CAM_EXPECT(p.value().codes.size() == 7);
  CAM_EXPECT(p.value().codes[5].firstX10 == 1100 && p.value().codes[5].lastX10 == 1120);
  CAM_EXPECT(p.value().codes[2].firstX10 == 434);
  CAM_EXPECT(p.value().codes[6].note == std::optional<std::string>("not confirmed"));
  CAM_EXPECT(workOffsetNames(p.value().registers) == (std::vector<std::string>{"W1", "X1", "X2", "X3"}));
  // The writer's canonical text reads back to the same profile, and writes to the same text.
  const std::string out = writeControllerProfile(p.value());
  auto again = readControllerProfile(out);
  CAM_ASSERT(again.ok());
  CAM_EXPECT(again.value() == p.value());
  CAM_EXPECT(writeControllerProfile(again.value()) == out);
}

CAM_TEST(ControllerProfile, HaasProfileShape) {
  auto p = readControllerProfile(testdata::haasText());
  CAM_ASSERT(p.ok());
  CAM_EXPECT(p.value().id == "haas-classic-mill-9x");
  CAM_EXPECT(!p.value().placeholder);
  CAM_EXPECT(workOffsetNames(p.value().registers).size() == 6 + 99);
  for (const CodeEntry& c : p.value().codes) CAM_EXPECT(c.behaviour != "unset");
}

CAM_TEST(ControllerProfile, K1SkeletonIsAPlaceholderWithEverythingUnset) {
  auto p = readControllerProfile(testdata::k1Text());
  CAM_ASSERT(p.ok());
  CAM_EXPECT(p.value().placeholder);
  CAM_EXPECT(p.value().settings.empty());
  for (const CodeEntry& c : p.value().codes) CAM_EXPECT(c.behaviour == "unset");
  for (const auto& [k, v] : p.value().lexical) CAM_EXPECT(v.kind == ParamValue::Kind::kUnset);
  for (const auto& [k, v] : p.value().powerUp) CAM_EXPECT(v.kind == ParamValue::Kind::kUnset);
  CAM_EXPECT(p.value().registers.workOffsetsUnset);
  CAM_EXPECT(p.value().registers.h.kind == ParamValue::Kind::kUnset);
}

CAM_TEST(ControllerProfile, VersionsAndStructure) {
  refused(replace(kSmall, "hsim.controller/1", "hsim.controller/2"), {"schema", "not supported"}, ErrorCode::kUnsupported,
          true);
  refused(replace(kSmall, "\"placeholder\": false,", "\"placeholder\": false, \"extra\": 1,"), {"extra", "unknown key"},
          ErrorCode::kParse, true);
  refused(replace(kSmall, "\"name\": \"small test control\",", ""), {"name", "missing"}, ErrorCode::kParse, true);
  refused(replace(kSmall, "\"m_code_timing\": \"after_motion\",", ""), {"lexical.m_code_timing", "missing"});
  refused(replace(kSmall, "\"units\": \"mm\"", "\"units\": \"mm\", \"spindle\": \"M3\""), {"power_up.spindle", "unknown key"});
  refused(replace(kSmall, "\"label\": \"BD\"", "\"label\": \"BD\", \"colour\": \"red\""), {"settings.block_delete.colour", "unknown key"});
  refused(replace(kSmall, "\"G0\": {\"behaviour\": \"motion.rapid\"}", "\"G0\": {\"behaviour\": \"motion.rapid\"}, \"G0\": {\"behaviour\": \"motion.rapid\"}"),
          {"controller: "}, ErrorCode::kParse, true);  // duplicate JSON key
  refused(replace(kSmall, "\"id\": \"small-test\"", "\"id\": \"Small Test\""), {"id"});
  refused(replace(kSmall, "\"h\": [1, 20]", "\"h\": [20, 1]"), {"registers.h"});
  refused(replace(kSmall, "\"n_from\": 1", "\"n_from\": null"), {"codes.G110-G112.n_from", "null"});
}

CAM_TEST(ControllerProfile, CodesAndBehaviours) {
  refused(replace(kSmall, "\"motion.rapid\"", "\"motion.teleport\""), {"codes.G0.behaviour", "unknown behaviour 'motion.teleport'"});
  refused(replace(kSmall, "\"G0\":", "\"G00\":"), {"codes.G00", "not a canonical code"}, ErrorCode::kParse, true);
  refused(replace(kSmall, "\"G0\":", "\"g0\":"), {"codes.g0", "not a canonical code"});
  refused(replace(kSmall, "\"G43.4\":", "\"G43.45\":"), {"codes.G43.45", "not a canonical code"});
  refused(replace(kSmall, "\"M6\":", "\"M6.1\":"), {"codes.M6.1", "not a canonical code"});
  refused(replace(kSmall, "\"G110-G112\":", "\"G112-G110\":"), {"not a canonical code"});
  // Duplicate codes through a range.
  refused(replace(kSmall, "\"M6\": {\"behaviour\": \"unset\", \"note\": \"not confirmed\"}",
                  "\"M6\": {\"behaviour\": \"unset\"}, \"G111\": {\"behaviour\": \"unset\"}"),
          {"codes.G111", "G111 is already listed as G110-G112"});
  // Parameters: unknown, missing, wrong type, "unset" where not allowed.
  refused(replace(kSmall, "\"direction\": \"cw\",", "\"direction\": \"cw\", \"speed\": 3,"),
          {"codes.G2.speed", "unknown parameter of behaviour motion.arc", "direction, tolerance"});
  refused(replace(kSmall, "\"direction\": \"cw\", ", ""), {"codes.G2.direction", "missing parameter"});
  refused(replace(kSmall, "\"direction\": \"cw\"", "\"direction\": \"up\""), {"codes.G2.direction", "cw, ccw"});
  refused(replace(kSmall, "\"direction\": \"cw\"", "\"direction\": \"unset\""), {"codes.G2.direction", "\"unset\" is not allowed"});
  refused(replace(kSmall, "\"register\": \"W1\"", "\"register\": \"G54\""), {"codes.G54.register", "registers.work_offsets"});
  refused(replace(kSmall, "\"n_from\": 1", "\"n_from\": 2"), {"codes.G110-G112.register", "'X4' is not in registers.work_offsets"});
  refused(replace(kSmall, "\"reason\": \"no TCPC\", ", ""), {"codes.G43.4.reason", "missing parameter"});
  refused(replace(kSmall, "\"applies\": \"rotary_machines\"", "\"applies\": \"sometimes\""), {"codes.G43.4.applies"});
}

CAM_TEST(ControllerProfile, SettingsAndReferences) {
  // Referenced but not declared.
  refused(replace(kSmall, "{\"setting\": \"tol\"}", "{\"setting\": \"tolerance\"}"),
          {"codes.G2.tolerance", "setting 'tolerance' is not declared"});
  // Declared but never used.
  refused(replace(kSmall, "\"tol\": {", "\"spare\": {\"type\": \"bool\"},\n    \"tol\": {"),
          {"settings.spare", "declared but no code"});
  // Type mismatch: a switch where a length is needed.
  refused(replace(kSmall, "{\"setting\": \"tol\"}", "{\"setting\": \"block_delete\"}"),
          {"codes.G2.tolerance", "setting 'block_delete' is switch"});
  // A parameter that cannot be a setting.
  refused(replace(kSmall, "\"direction\": \"cw\"", "\"direction\": {\"setting\": \"tol\"}"),
          {"codes.G2.direction", "cannot be a setting reference"});
  // Declarations.
  refused(replace(kSmall, "\"type\": \"length\", \"min\": 0", "\"type\": \"enum\", \"min\": 0"), {"settings.tol"});
  refused(replace(kSmall, "\"type\": \"switch\"", "\"type\": \"colour\""), {"settings.block_delete.type", "unknown type"});
  refused(replace(kSmall, "\"label\": \"BD\"", "\"label\": \"BD\", \"alarm\": {\"rule\": \"h_must_match_t\"}"),
          {"settings.block_delete.alarm", "bool"});
  refused(replace(kSmall, "\"tol\": {", "\"al\": {\"type\": \"bool\", \"alarm\": {\"rule\": \"spindle_on_fire\"}},\n    \"tol\": {"),
          {"settings.al.alarm.rule", "unknown alarm rule"});
  // An alarm setting needs no user and may carry the control's number and text.
  auto ok = readControllerProfile(replace(kSmall, "\"tol\": {",
                                          "\"al\": {\"type\": \"bool\", \"label\": \"Setting 15\", \"alarm\": {\"rule\": "
                                          "\"h_must_match_t\", \"number\": 332, \"text\": \"H AND T NOT MATCHED\"}},\n    \"tol\": {"));
  if (!ok.ok()) fail(ok.error().message);
  CAM_ASSERT(ok.ok());
  CAM_EXPECT(ok.value().settings[1].alarm->number == std::optional<long long>(332));
  CAM_EXPECT(readControllerProfile(writeControllerProfile(ok.value())).value() == ok.value());
}

CAM_TEST(ControllerProfile, LexicalAndPowerUp) {
  refused(replace(kSmall, "\"letters\": \"GMNXYZF\"", "\"letters\": \"GMNXYZFG\""), {"lexical.letters"});
  refused(replace(kSmall, "\"letters\": \"GMNXYZF\"", "\"letters\": \"gm\""), {"lexical.letters"});
  refused(replace(kSmall, "[\"G80 G0\"]", "[\"G80 G1\"]"), {"lexical.group_conflict_exceptions", "'G80 G1'"});
  refused(replace(kSmall, "[\"G80 G0\"]", "[\"G80 G54\"]"), {"lexical.group_conflict_exceptions", "not in one modal group"});
  refused(replace(kSmall, "\"motion\": \"G0\"", "\"motion\": \"G1\""), {"power_up.motion", "'G1' is not listed"});
  refused(replace(kSmall, "\"motion\": \"G0\"", "\"motion\": \"G2\""), {"power_up.motion", "'G2' is motion.arc"});
  refused(replace(kSmall, "\"work_offset\": \"W1\"", "\"work_offset\": \"G54\""), {"power_up.work_offset"});
  refused(replace(kSmall, "\"comments\": [\"parentheses\"]", "\"comments\": [\"braces\"]"), {"lexical.comments"});
}

CAM_TEST(ControllerProfile, CatalogueIsConsistent) {
  std::set<std::string> names;
  for (const BehaviourSpec& b : behaviourCatalogue()) {
    CAM_EXPECT(names.insert(b.name).second);
    CAM_EXPECT(findBehaviour(b.name) == &b);
    std::set<std::string> params;
    for (const ParamSpec& p : b.params) CAM_EXPECT(params.insert(p.name).second);
  }
  CAM_EXPECT(findBehaviour("refuse") != nullptr && findBehaviour("unset") != nullptr);
  CAM_EXPECT(behaviourFamily("cycle.drill") == "cycle");
  CAM_EXPECT(parseCode("G43.4")->x10 == 434);
  CAM_EXPECT(!parseCode("G043"));
  CAM_EXPECT(codeName('G', 1120) == "G112");
}
