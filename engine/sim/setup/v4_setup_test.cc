// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
//
// RFC 0011 card C5 (with RFC 0010 section 4): hsim.machine/4 and hsim.job/4. The /4 machine file
// names its controller profile and gives that profile's settings; the profile must load and
// compile before a run; a /3 file means the Haas classic profile and its /4 conversion means the
// same dialect; job registers are checked against the profile; rotary keys.
#include <algorithm>
#include <string>
#include <vector>

#include "engine/sim/setup/convert_v3.h"
#include "engine/sim/setup/hsim_setup.h"
#include "engine/sim/setup/prerun_check.h"
#include "engine/sim/setup/setup_test_data.h"
#include "engine/sim/setup/v3_dialect.h"
#include "engine/testing/cam_test.h"
#include "engine/testing/data_file.h"

using namespace cam;
using namespace cam::sim::setup;
using testdata::jobText;
using testdata::shopMachineText;
using testdata::testMachineText;

namespace {

namespace ctl = ::cam::sim::controller;

std::string haasProfileText() { return testing::readDataFile("controllers/haas_classic.controller.json"); }
std::string k1ProfileText() { return testing::readDataFile("controllers/infimaker_k1.controller.json"); }
std::string k1MachineText() { return testing::readDataFile("fixtures/hsim/v3/infimaker_k1.machine.json"); }

bool contains(const std::string& text, const std::string& part) { return text.find(part) != std::string::npos; }

// The /4 text of a /3 file (the writer converts), read back with the Haas profile attached.
MachineFile v4Of(const std::string& v3Text) {
  auto v3 = parseMachineFile(v3Text);
  if (!v3.ok()) {
    testing::reportFailure(__FILE__, __LINE__, v3.error().message);
    return {};
  }
  auto v4 = parseMachineFile(writeMachineFile(v3.value()));
  if (!v4.ok()) {
    testing::reportFailure(__FILE__, __LINE__, v4.error().message);
    return {};
  }
  MachineFile f = std::move(v4).value();
  CAM_EXPECT(f.version == 4);
  CAM_EXPECT(attachControllerProfile(f, haasProfileText()).ok());
  return f;
}

const Issue* findIssue(const std::vector<Issue>& issues, IssueKind kind) {
  for (const Issue& i : issues)
    if (i.kind == kind) return &i;
  return nullptr;
}

std::vector<Issue> check(const MachineFile& machine, const JobFile& job, const std::string& program = "G54\nM30\n") {
  const Setup s{machine, job};
  return prerunCheck(s, scanRun(s, program, "", {}));
}

JobFile job(const std::string& name) {
  auto j = parseJobFile(jobText(name));
  if (!j.ok()) {
    testing::reportFailure(__FILE__, __LINE__, j.error().message);
    return {};
  }
  return std::move(j).value();
}

// A /4 job text: vise_basic under a /4 header with `edit` applied.
std::string v4JobText() { return REPLACE(jobText("vise_basic"), "hsim.job/3", "hsim.job/4"); }

}  // namespace

// --- reading and writing /4 ---------------------------------------------------------------------

CAM_TEST(MachineV4, WriterWritesVersion4) {
  auto v3 = parseMachineFile(testMachineText());
  CAM_ASSERT(v3.ok());
  CAM_EXPECT(v3.value().version == 3);
  const std::string text = writeMachineFile(v3.value());
  CAM_EXPECT(contains(text, R"("schema": "hsim.machine/4")"));
  CAM_EXPECT(contains(text, R"("controller_profile": {"path": "haas_classic.controller.json", "id": "haas-classic-mill-9x"})"));
  CAM_EXPECT(contains(text, R"("controller_settings": {)"));
  CAM_EXPECT(!contains(text, R"("controller": )"));
  CAM_EXPECT(!contains(text, "h_must_match_t\": " + std::string(v3.value().shopRules.hMustMatchT ? "true" : "false") +
                                 ", \"d_must"));  // H = T moved into the settings
  auto f = parseMachineFile(text);
  CAM_ASSERT(f.ok());
  const MachineFile& m = f.value();
  CAM_EXPECT(m.version == 4);
  CAM_EXPECT(m.controllerProfileRef.path == kHaasClassicProfileFile && m.controllerProfileRef.id == kHaasClassicProfileId);
  CAM_EXPECT(m.controllerSettings.at("h_must_match_t") == ctl::SettingValue::of(v3.value().shopRules.hMustMatchT));
  CAM_EXPECT(m.shopRules.hMustMatchT == v3.value().shopRules.hMustMatchT);
  CAM_EXPECT(!m.loadedProfile);
  CAM_EXPECT(writeMachineFile(m) == text);  // fixed point
}

CAM_TEST(MachineV4, SettingsKeepTheirJsonType) {
  const MachineFile f = v4Of(shopMachineText());
  using K = ctl::SettingValue::Kind;
  // coordinate_system "haas" becomes the behaviour it stands for.
  CAM_EXPECT(f.controllerSettings.at("coordinate_system") == ctl::SettingValue::of(std::string("persistent_through_reset")));
  CAM_EXPECT(f.profile.coordinateSystem == CoordinateSystemStyle::kHaas);
  CAM_EXPECT(f.controllerSettings.at("g73_retract").kind == K::kNumber);
  CAM_EXPECT(f.controllerSettings.at("control").kind == K::kText);
  // The derived classic view equals what the /3 reader read.
  auto v3 = parseMachineFile(shopMachineText());
  CAM_ASSERT(v3.ok());
  const ControllerProfile &p = v3.value().profile, &q = f.profile;
  CAM_EXPECT(p.control == q.control && p.powerUpUnits == q.powerUpUnits && p.dOffsetMeasure == q.dOffsetMeasure &&
             p.compStartup == q.compStartup && p.compStyle == q.compStyle && p.g73Retract == q.g73Retract &&
             p.g83Clearance == q.g83Clearance && p.g83RetractAboveR == q.g83RetractAboveR &&
             p.arcRadiusTolerance == q.arcRadiusTolerance && p.blockDelete == q.blockDelete &&
             p.blockDeleteEither == q.blockDeleteEither && p.maxSubprogramNesting == q.maxSubprogramNesting &&
             p.compMaxNonPlaneBlocks == q.compMaxNonPlaneBlocks && p.dwellPWithoutDecimal == q.dwellPWithoutDecimal &&
             p.skipSameToolChange == q.skipSameToolChange && p.g76G77Shift == q.g76G77Shift &&
             p.coordinateSystem == q.coordinateSystem && p.g154SelectsWorkOffset == q.g154SelectsWorkOffset &&
             p.optionalStop == q.optionalStop && p.g28CancelsLengthOffset == q.g28CancelsLengthOffset &&
             p.toolChangeXY == q.toolChangeXY && p.circularPocketPath == q.circularPocketPath &&
             p.g53IgnoresLengthOffset == q.g53IgnoresLengthOffset && p.g72FirstHole == q.g72FirstHole);
  // Placeholders follow the renamed keys.
  CAM_EXPECT(isPlaceholder(f, "controller_settings.arc_radius_tolerance"));
  CAM_EXPECT(!isPlaceholder(f, "controller_profile.arc_radius_tolerance"));
}

CAM_TEST(MachineV4, ReaderErrors) {
  auto v3 = parseMachineFile(testMachineText());
  CAM_ASSERT(v3.ok());
  const std::string m = writeMachineFile(v3.value());
  auto expectError = [](const std::string& text, const std::string& part, int line) {
    auto r = parseMachineFile(text);
    if (r.ok() || !contains(r.error().message, part))
      testing::reportFailure(__FILE__, line, "expected an error containing '" + part + "', got " +
                                                 (r.ok() ? std::string("success") : r.error().message));
  };
  const std::string ref = R"("controller_profile": {"path": "haas_classic.controller.json", "id": "haas-classic-mill-9x"},)";
  // The /3 controller family is not a /4 key.
  expectError(REPLACE(m, ref, ref + "\n  \"controller\": \"haas\","), "machine: controller: unknown field", __LINE__);
  expectError(REPLACE(m, ref, R"("controller_profile": {"path": "", "id": "haas-classic-mill-9x"},)"),
              "controller_profile.path: must not be empty", __LINE__);
  expectError(REPLACE(m, ref, R"("controller_profile": {"path": "a.controller.json"},)"), "controller_profile.id: missing",
              __LINE__);
  expectError(REPLACE(m, ref, R"("controller_profile": {"path": "a", "id": "b", "sha": "c"},)"),
              "controller_profile.sha: unknown field", __LINE__);
  expectError(REPLACE(m, R"("g73_retract": 0.5,)", R"("g73_retract": [0.5],)"),
              "controller_settings.g73_retract: expected true, false, a number, a string, or \"unset\"", __LINE__);
  // Rotary keys on a machine without rotary joints.
  expectError(REPLACE(m, ref, ref + "\n  \"rapid_path\": \"unset\","), "rapid_path: the machine has no rotary joint", __LINE__);
  expectError(REPLACE(m, ref, ref + "\n  \"rotary\": {},"), "rotary: the machine has no rotary joint", __LINE__);
  // shop_rules.h_must_match_t is a controller setting in /4.
  expectError(REPLACE(m, R"("shop_rules": {"d_must_match_t")", R"("shop_rules": {"h_must_match_t": true, "d_must_match_t")"),
              "shop_rules.h_must_match_t: unknown field", __LINE__);
}

CAM_TEST(MachineV4, ToVersion4) {
  auto v3 = parseMachineFile(testMachineText());
  CAM_ASSERT(v3.ok());
  auto v4 = toVersion4(v3.value(), "../../controllers/haas_classic.controller.json");
  CAM_ASSERT(v4.ok());
  CAM_EXPECT(v4.value().controllerProfileRef.path == "../../controllers/haas_classic.controller.json");
  CAM_EXPECT(v4.value().controllerSettings == v3Settings(v3.value()));
  auto again = toVersion4(v4.value(), "other");
  CAM_ASSERT(again.ok());
  CAM_EXPECT(again.value().controllerProfileRef.path == "../../controllers/haas_classic.controller.json");  // unchanged
  // A /3 file whose controller is not Haas means no profile hsim has (RFC 0011 section 1).
  auto k1 = parseMachineFile(k1MachineText());
  CAM_ASSERT(k1.ok());
  auto refused = toVersion4(k1.value(), "x.controller.json");
  CAM_ASSERT(!refused.ok());
  CAM_EXPECT(refused.error().code == ErrorCode::kUnsupported);
  CAM_EXPECT(refused.error().message ==
             "hsim.machine/3 means the Haas classic dialect; this file says 'fanuc'; convert it to /4 with a "
             "controller profile");
  // The writer still writes it, naming a profile that is no shipped profile: it stays "cannot verify".
  const std::string text = writeMachineFile(k1.value());
  CAM_EXPECT(contains(text, R"("controller_profile": {"path": "unconverted-fanuc.controller.json", "id": "unconverted-fanuc"})"));
  CAM_EXPECT(contains(text, R"("rotary": {)") && contains(text, R"("rapid_path": "unset")"));
  auto read = parseMachineFile(text);
  CAM_ASSERT(read.ok());
  CAM_EXPECT(read.value().rotary.size() == 2);
  auto issues = check(read.value(), job("vise_basic"));
  const Issue* i = findIssue(issues, IssueKind::kControllerProfile);
  CAM_ASSERT(i != nullptr);
  CAM_EXPECT(i->severity == Severity::kCannotVerify);
  CAM_EXPECT(i->message ==
             "controller profile 'unconverted-fanuc.controller.json' did not load: the profile file was not loaded");
}

// --- a /3 file and its /4 conversion mean the same --------------------------------------------------

CAM_TEST(MachineV4, ConversionMeansTheSameDialect) {
  const std::vector<std::string> files = {
      "fixtures/hsim/v3/test_vmc.machine.json", "fixtures/hsim/v3/shop_haas_vmc.machine.json",
      "fixtures/hsim/v3/test_vmc_inch_g53.machine.json"};
  for (const std::string& path : files) {
    const std::string text = testing::readDataFile(path);
    auto v3 = parseMachineFile(text);
    CAM_ASSERT(v3.ok());
    const MachineFile v4 = v4Of(text);
    auto d3 = machineDialect(v3.value());
    auto d4 = machineDialect(v4);
    CAM_ASSERT(d3.ok() && d4.ok());
    if (!(*d3.value() == *d4.value())) testing::reportFailure(__FILE__, __LINE__, path + ": dialects differ");
    // One run's dialect (v3Dialect needs one block delete position).
    for (BlockDeleteRun run : {BlockDeleteRun::kOn, BlockDeleteRun::kOff}) {
      const Setup s3 = withBlockDelete(Setup{v3.value(), {}}, run);
      const Setup s4 = withBlockDelete(Setup{v4, {}}, run);
      auto r3 = v3Dialect(s3.machine);
      auto r4 = machineDialect(s4.machine);
      CAM_ASSERT(r3.ok() && r4.ok());
      if (!(*r3.value() == *r4.value())) testing::reportFailure(__FILE__, __LINE__, path + ": run dialects differ");
    }
  }
}

CAM_TEST(MachineV4, ConversionGivesTheSamePrerunVerdict) {
  struct Case {
    std::string machine, job, program;
  };
  const std::vector<Case> cases = {
      {testMachineText(), "vise_basic", "G54\nT1 M06\nG43 H1 Z50.\nS20000 M03\nM30\n"},
      {shopMachineText(), "shop_template", "G54\nT1 M06\nG43 H1 Z50.\nM30\n"}};
  for (const Case& c : cases) {
    auto v3 = parseMachineFile(c.machine);
    CAM_ASSERT(v3.ok());
    const MachineFile v4 = v4Of(c.machine);
    const JobFile j = job(c.job);
    const auto a = check(v3.value(), j, c.program);
    const auto b = check(v4, j, c.program);
    CAM_ASSERT(a.size() == b.size());
    for (std::size_t i = 0; i < a.size(); ++i) {
      CAM_EXPECT(a[i].kind == b[i].kind && a[i].severity == b[i].severity && a[i].line == b[i].line);
      // Placeholder messages name the renamed field; every other message is the same.
      if (a[i].kind != IssueKind::kPlaceholderData) CAM_EXPECT(a[i].message == b[i].message);
    }
  }
}

// --- the profile must load ---------------------------------------------------------------------

CAM_TEST(MachineV4, ProfileMustLoad) {
  auto read = parseMachineFile(writeMachineFile(parseMachineFile(testMachineText()).value()));
  CAM_ASSERT(read.ok());
  const JobFile j = job("vise_basic");
  auto profileIssue = [&](const MachineFile& f) -> std::string {
    const auto issues = check(f, j);
    const Issue* i = findIssue(issues, IssueKind::kControllerProfile);
    return i ? i->message : std::string();
  };
  const std::string head = "controller profile 'haas_classic.controller.json' did not load: ";

  // Not attached: the caller did not load it.
  MachineFile f = read.value();
  CAM_EXPECT(profileIssue(f) == head + "the profile file was not loaded");
  auto inputs = buildSimulationInputs(Setup{f, j}, {});
  CAM_ASSERT(!inputs.ok());
  CAM_EXPECT(inputs.error().message == head + "the profile file was not loaded");

  // Text that does not read.
  CAM_EXPECT(!attachControllerProfile(f, "{").ok());
  CAM_EXPECT(contains(profileIssue(f), head + "controller:"));

  // Another profile than the file names.
  CAM_EXPECT(!attachControllerProfile(f, k1ProfileText()).ok());
  CAM_EXPECT(profileIssue(f) == head + "the file's id is \"infimaker-k1-unknown\", the machine file names \"haas-classic-mill-9x\"");

  // The right profile: no issue, and the run builds.
  CAM_ASSERT(attachControllerProfile(f, haasProfileText()).ok());
  CAM_EXPECT(profileIssue(f).empty());
  CAM_EXPECT(f.profileLoadError.empty());
  CAM_EXPECT(buildSimulationInputs(Setup{f, j}, {}).ok());

  // Settings the profile does not accept: missing, extra, wrong type.
  MachineFile missing = f;
  missing.controllerSettings.erase("g73_retract");
  CAM_EXPECT(contains(profileIssue(missing), head + "controller_settings.g73_retract"));
  MachineFile extra = f;
  extra.controllerSettings["rotary_feed_g94"] = ctl::SettingValue::unset();
  CAM_EXPECT(contains(profileIssue(extra), head + "controller_settings.rotary_feed_g94"));
  MachineFile wrong = f;
  wrong.controllerSettings["g73_retract"] = ctl::SettingValue::of(std::string("half a mm"));
  CAM_EXPECT(contains(profileIssue(wrong), head + "controller_settings.g73_retract"));
  CAM_EXPECT(!buildSimulationInputs(Setup{wrong, j}, {}).ok());

  // A /3 file names no profile file.
  auto v3 = parseMachineFile(testMachineText());
  CAM_ASSERT(v3.ok());
  CAM_EXPECT(attachControllerProfile(v3.value(), haasProfileText()).error().code == ErrorCode::kUnsupported);
}

CAM_TEST(MachineV4, CyclesComeFromTheProfile) {
  MachineFile f = v4Of(testMachineText());
  f.machine.capabilities.cycles = {"G81", "G83"};
  const auto clean = check(f, job("vise_basic"));
  CAM_EXPECT(!findIssue(clean, IssueKind::kCycleNotInDialect));
  f.machine.capabilities.cycles = {"G81", "G87"};
  const auto issues = check(f, job("vise_basic"));
  const Issue* i = findIssue(issues, IssueKind::kCycleNotInDialect);
  CAM_ASSERT(i != nullptr);
  CAM_EXPECT(i->severity == Severity::kCannotVerify);
  CAM_EXPECT(i->message ==
             "capabilities.cycles[1]: G87 is not a canned cycle of controller profile 'haas-classic-mill-9x' (the post "
             "may write only cycles the control runs); the post could write a cycle the control would refuse");
}

CAM_TEST(MachineV4, BlockDeleteEither) {
  MachineFile f = v4Of(testMachineText());
  f.controllerSettings["block_delete"] = ctl::SettingValue::of(std::string("either"));
  applyClassicSettingsView(f);
  CAM_EXPECT(f.profile.blockDeleteEither);
  CAM_EXPECT(!buildSimulationInputs(Setup{f, job("vise_basic")}, {}).ok());
  CAM_EXPECT(machineDialect(f).ok());  // the pre-run check still has the dialect
  for (BlockDeleteRun run : {BlockDeleteRun::kOn, BlockDeleteRun::kOff}) {
    const Setup s = withBlockDelete(Setup{f, job("vise_basic")}, run);
    CAM_EXPECT(s.machine.controllerSettings.at("block_delete") == ctl::SettingValue::of(run == BlockDeleteRun::kOn));
    auto in = buildSimulationInputs(s, {});
    CAM_ASSERT(in.ok());
    CAM_EXPECT(sim::blockDeleteSwitch(in.value().options) == std::optional<bool>(run == BlockDeleteRun::kOn));
  }
}

// --- job registers against the profile --------------------------------------------------------------

CAM_TEST(JobV4, NamesAndRangesComeFromTheProfile) {
  // /3 job files keep the Haas names and ranges in the reader.
  auto bad3 = parseJobFile(REPLACE(jobText("vise_basic"), R"("G54": [-350.0, -200.0, -400.0])",
                                   R"("G54": [-350.0, -200.0, -400.0], "G54.1 P1": [0, 0, 0])"));
  CAM_ASSERT(!bad3.ok());
  CAM_EXPECT(contains(bad3.error().message, "unknown work offset"));
  // /4 job files read any name and registers up to 9999; the profile decides before the run.
  const std::string text = REPLACE(REPLACE(v4JobText(), R"("G54": [-350.0, -200.0, -400.0])",
                                           R"("G54": [-350.0, -200.0, -400.0], "G54.1 P1": [0, 0, 0])"),
                                   R"("length_offsets": {)",
                                   R"("length_offsets": {"250": {"geometry": 100, "wear": 0}, )");
  auto j = parseJobFile(text);
  if (!j.ok()) testing::reportFailure(__FILE__, __LINE__, j.error().message);
  CAM_ASSERT(j.ok());
  CAM_EXPECT(j.value().workOffsets.back().code == "G54.1 P1");  // unknown names after the known ones
  CAM_EXPECT(j.value().lengthOffsets.count(250) == 1);
  auto again = parseJobFile(writeJobFile(j.value()));
  CAM_ASSERT(again.ok());
  CAM_EXPECT(writeJobFile(again.value()) == writeJobFile(j.value()));

  const auto issues = check(v4Of(testMachineText()), j.value());
  std::vector<std::string> messages;
  for (const Issue& i : issues)
    if (i.kind == IssueKind::kRegisterNotInProfile) {
      CAM_EXPECT(i.severity == Severity::kError && i.line == 0);
      messages.push_back(i.message);
    }
  CAM_ASSERT(messages.size() == 2);
  CAM_EXPECT(messages[0] ==
             "work_offsets \"G54.1 P1\" is not a work offset of the controller profile \"haas-classic-mill-9x\" "
             "(registers.work_offsets)");
  CAM_EXPECT(messages[1] ==
             "length_offsets H250 is outside the control's H registers 1..200 (the controller profile "
             "\"haas-classic-mill-9x\", registers.h)");
  // The /3 fixtures pass on the Haas profile (their reader already held them to its ranges).
  const auto fixtureIssues = check(v4Of(testMachineText()), job("vise_basic"));
  CAM_EXPECT(!findIssue(fixtureIssues, IssueKind::kRegisterNotInProfile));

  auto big = parseJobFile(REPLACE(v4JobText(), R"("length_offsets": {)", R"("length_offsets": {"10000": {"geometry": 1, "wear": 0}, )"));
  CAM_ASSERT(!big.ok());
  CAM_EXPECT(contains(big.error().message, "register must be an integer 1..9999"));
  auto spaced = parseJobFile(REPLACE(v4JobText(), R"("G54": [-350.0, -200.0, -400.0])",
                                     R"("G54": [-350.0, -200.0, -400.0], " G55": [0, 0, 0])"));
  CAM_ASSERT(!spaced.ok());
}

CAM_TEST(JobV4, WorkOffsetPose) {
  const std::string anchor = R"("g52_at_start": )";
  auto with = [&](const std::string& pose) { return REPLACE(v4JobText(), anchor, R"("work_offset_pose_deg": )" + pose + ", " + anchor); };
  auto j = parseJobFile(with(R"({"B": 0, "C": -90})"));
  if (!j.ok()) testing::reportFailure(__FILE__, __LINE__, j.error().message);
  CAM_ASSERT(j.ok());
  CAM_EXPECT(j.value().workOffsetPose.size() == 2);
  CAM_EXPECT_NEAR(j.value().workOffsetPose.at("C"), -kPi / 2, 1e-15);
  const std::string written = writeJobFile(j.value());
  CAM_EXPECT(contains(written, R"("work_offset_pose_deg": {"B": 0, "C": -90},)"));
  auto again = parseJobFile(written);
  CAM_ASSERT(again.ok());
  CAM_EXPECT(writeJobFile(again.value()) == written);
  auto unset = parseJobFile(with(R"("unset")"));
  CAM_ASSERT(unset.ok());
  CAM_EXPECT(unset.value().workOffsetPose.empty());
  CAM_EXPECT(!contains(writeJobFile(unset.value()), "work_offset_pose"));
  auto badAddress = parseJobFile(with(R"({"X": 0})"));
  CAM_ASSERT(!badAddress.ok());
  CAM_EXPECT(contains(badAddress.error().message, "work_offset_pose_deg.X: expected a rotary address A, B or C"));
  // Not a /3 key.
  auto v3 = parseJobFile(REPLACE(jobText("vise_basic"), anchor, R"("work_offset_pose_deg": "unset", )" + anchor));
  CAM_ASSERT(!v3.ok());
  CAM_EXPECT(contains(v3.error().message, "work_offset_pose_deg: unknown field"));
}

// --- rotary machines ---------------------------------------------------------------------------

namespace {

// The K1 placeholder as a /4 file naming the K1 placeholder profile (which declares no settings).
std::string k1V4Text() {
  auto k1 = parseMachineFile(k1MachineText());
  if (!k1.ok()) {
    testing::reportFailure(__FILE__, __LINE__, k1.error().message);
    return {};
  }
  MachineFile f = k1.value();
  f.machine.controller = ControllerFamily::kHaas;  // only to convert; the profile is replaced below
  MachineFile v4 = toVersion4(f, "../../../controllers/infimaker_k1.controller.json").value();
  v4.controllerProfileRef.id = "infimaker-k1-unknown";
  v4.controllerSettings.clear();
  std::erase_if(v4.placeholders, [](const Placeholder& p) { return p.field.rfind("controller_settings", 0) == 0; });
  return writeMachineFile(v4);
}

}  // namespace

CAM_TEST(MachineV4, RotaryKeys) {
  const std::string text = k1V4Text();
  CAM_EXPECT(contains(text, "\"rotary\": {\n    \"B\": {\"interpolation\": \"unset\", \"wrap\": \"unset\"},\n"
                            "    \"C\": {\"interpolation\": \"unset\", \"wrap\": \"unset\"}\n  },\n  \"rapid_path\": \"unset\","));
  auto read = parseMachineFile(text);
  if (!read.ok()) testing::reportFailure(__FILE__, __LINE__, read.error().message);
  CAM_ASSERT(read.ok());
  const std::string b = R"("B": {"interpolation": "unset", "wrap": "unset"})";
  const std::string c = R"("C": {"interpolation": "unset", "wrap": "unset"})";
  auto withB = [&](const std::string& v) { return parseMachineFile(REPLACE(text, b, v)); };
  auto withC = [&](const std::string& v) { return parseMachineFile(REPLACE(text, c, v)); };
  auto good = withC(R"("C": {"interpolation": "joint_linear", "wrap": "shortest_path"})");
  CAM_ASSERT(good.ok());
  CAM_EXPECT(good.value().rotary.at("C").interpolation == sim::RotaryInterpolation::kJointLinear &&
             good.value().rotary.at("C").wrap == sim::RotaryWrap::kShortestPath);
  CAM_EXPECT(withB(R"("B": {"interpolation": "joint_linear", "wrap": "not_continuous"})").ok());
  // B is limited, C continuous.
  CAM_EXPECT(contains(withB(R"("B": {"interpolation": "unset", "wrap": "unwound"})").error().message,
                      "rotary.B.wrap: a limited joint is \"not_continuous\""));
  CAM_EXPECT(contains(withC(R"("C": {"interpolation": "unset", "wrap": "not_continuous"})").error().message,
                      "rotary.C.wrap: the joint is continuous"));
  CAM_EXPECT(contains(withC(R"("A": {"interpolation": "unset", "wrap": "unset"})").error().message,
                      "rotary.A: no rotary joint has this address"));
  CAM_EXPECT(contains(parseMachineFile(REPLACE(text, ",\n    " + c, "")).error().message, "rotary.C: missing"));
  CAM_EXPECT(contains(parseMachineFile(REPLACE(text, "\n  \"rapid_path\": \"unset\",", "")).error().message,
                      "rapid_path: missing"));
  CAM_EXPECT(contains(withC(R"("C": {"interpolation": "linear", "wrap": "unset"})").error().message,
                      "rotary.C.interpolation: unknown value"));
  // Round trip.
  CAM_EXPECT(writeMachineFile(good.value()) == REPLACE(text, c, R"("C": {"interpolation": "joint_linear", "wrap": "shortest_path"})"));
}

CAM_TEST(MachineV4, K1PlaceholderProfile) {
  auto read = parseMachineFile(k1V4Text());
  CAM_ASSERT(read.ok());
  MachineFile f = std::move(read).value();
  CAM_ASSERT(attachControllerProfile(f, k1ProfileText()).ok());
  auto d = machineDialect(f);
  if (!d.ok()) testing::reportFailure(__FILE__, __LINE__, d.error().message);
  CAM_ASSERT(d.ok());
  CAM_EXPECT(d.value()->placeholder);
  // A /4 job for it: its registers cannot be checked (the profile's registers are unset).
  JobFile j = job("vise_basic");
  j.machineId = f.id;
  const auto issues = check(f, j);
  CAM_EXPECT(!findIssue(issues, IssueKind::kControllerProfile));
  CAM_EXPECT(!findIssue(issues, IssueKind::kUnsupportedController));
  int registers = 0;
  for (const Issue& i : issues)
    if (i.kind == IssueKind::kRegisterNotInProfile) {
      ++registers;
      CAM_EXPECT(i.severity == Severity::kCannotVerify);
    }
  CAM_EXPECT(registers == 3);  // work offsets, H, D
  // The rotary keys reach the interpreter.
  auto in = buildSimulationInputs(Setup{f, j}, {});
  CAM_ASSERT(in.ok());
  CAM_EXPECT(in.value().options.rotaryAxes.size() == 2 && in.value().options.rotaryAxes.count("B") == 1);
  CAM_EXPECT(in.value().options.rapidPath == sim::RapidPath::kUnset);
}

CAM_TEST(MachineV3, RotaryNeedsVersion4) {
  // A /3 Haas file with rotary joints reads, but a run on it cannot verify.
  auto haasK1 = parseMachineFile(REPLACE(k1MachineText(), R"("controller": "fanuc",)", R"("controller": "haas",)"));
  CAM_ASSERT(haasK1.ok());
  JobFile j = job("vise_basic");
  j.machineId = haasK1.value().id;
  const auto haasIssues = check(haasK1.value(), j);
  const Issue* i = findIssue(haasIssues, IssueKind::kFormatVersion);
  CAM_ASSERT(i != nullptr);
  CAM_EXPECT(i->severity == Severity::kCannotVerify);
  CAM_EXPECT(i->message ==
             "rotary machine needs hsim.machine/4: a version 3 file cannot say how its rotary axes move (rotary, "
             "rapid_path)");
  // The fanuc original keeps its one reason (unsupported_controller), as before.
  auto k1 = parseMachineFile(k1MachineText());
  CAM_ASSERT(k1.ok());
  const auto issues = check(k1.value(), j);
  CAM_EXPECT(findIssue(issues, IssueKind::kUnsupportedController) != nullptr);
  CAM_EXPECT(!findIssue(issues, IssueKind::kFormatVersion));
}

// --- card C5a: the converter (tools/hsim:convert_v3_to_v4) ------------------------------------------

CAM_TEST(ConvertV3, MachineFile) {
  const std::string path = "../../../controllers/haas_classic.controller.json";
  auto out = convertMachineText(shopMachineText(), path, haasProfileText());
  if (!out.ok()) testing::reportFailure(__FILE__, __LINE__, out.error().message);
  CAM_ASSERT(out.ok());
  const std::string& text = out.value();
  CAM_EXPECT(contains(text, "\"schema\": \"hsim.machine/4\""));
  CAM_EXPECT(contains(text, "\"controller_profile\": {\"path\": \"" + path + "\", \"id\": \"haas-classic-mill-9x\"}"));
  CAM_EXPECT(contains(text, "\"block_delete\": \"either\""));
  CAM_EXPECT(!contains(text, "\"controller\": "));
  // It is the writer's /4 text, and a /4 file comes back unchanged.
  CAM_EXPECT(text == writeMachineFile(toVersion4(parseMachineFile(shopMachineText()).value(), path).value()));
  auto again = convertMachineText(text, path, haasProfileText());
  CAM_ASSERT(again.ok());
  CAM_EXPECT(again.value() == text);
}

CAM_TEST(ConvertV3, MachineFileRefusals) {
  // Not Haas: no /4 form.
  auto k1 = convertMachineText(k1MachineText(), "../../../controllers/haas_classic.controller.json", haasProfileText());
  CAM_ASSERT(!k1.ok());
  CAM_EXPECT(k1.error().code == ErrorCode::kUnsupported);
  CAM_EXPECT(contains(k1.error().message, "machine: hsim.machine/3 means the Haas classic dialect; this file says 'fanuc'"));
  // The profile text given is not the Haas classic profile.
  auto other = convertMachineText(testMachineText(), "x.controller.json", k1ProfileText());
  CAM_ASSERT(!other.ok());
  CAM_EXPECT(contains(other.error().message, "machine: controller profile 'x.controller.json': "));
  CAM_EXPECT(contains(other.error().message, "\"infimaker-k1-unknown\""));
  // A file that does not read is the reader's error.
  auto bad = convertMachineText(REPLACE(testMachineText(), "\"units\": \"mm\"", "\"units\": \"cm\""), "x", haasProfileText());
  CAM_ASSERT(!bad.ok());
  CAM_EXPECT(contains(bad.error().message, "machine: units"));
}

CAM_TEST(ConvertV3, JobFileKeepsItsLayoutAndUnits) {
  const std::string v3 = jobText("shop_template");  // an inch job
  auto out = convertJobText(v3);
  if (!out.ok()) testing::reportFailure(__FILE__, __LINE__, out.error().message);
  CAM_ASSERT(out.ok());
  CAM_EXPECT(out.value() == REPLACE(v3, "\"schema\": \"hsim.job/3\"", "\"schema\": \"hsim.job/4\""));
  CAM_EXPECT(contains(out.value(), "\"units\": \"inch\""));
  auto again = convertJobText(out.value());
  CAM_ASSERT(again.ok());
  CAM_EXPECT(again.value() == out.value());
  // The schema line must be written the usual way (the text is edited, not rewritten).
  auto odd = convertJobText(REPLACE(v3, "\"schema\": \"hsim.job/3\"", "\"schema\":\"hsim.job/3\""));
  CAM_ASSERT(!odd.ok());
  CAM_EXPECT(odd.error().code == ErrorCode::kUnsupported);
  CAM_EXPECT(!convertJobText("{}").ok());
}

// --- card C6: the pre-run scanner reads codes through the dialect ------------------------------------

namespace {

// The shop machine (version 4) with the Haas classic profile relabelled: the tool change is M106,
// the work offset G54 is G354 (same register name), and M6 / G54 are not listed.
std::shared_ptr<const ctl::Dialect> relabelledShop() {
  std::string profile = haasProfileText();
  profile = REPLACE(profile, "\"M6\": {\"behaviour\": \"tool.change\"", "\"M106\": {\"behaviour\": \"tool.change\"");
  profile = REPLACE(profile, "\"G54\": {\"behaviour\": \"wcs.select\"", "\"G354\": {\"behaviour\": \"wcs.select\"");
  auto m = parseMachineFile(testing::readDataFile("fixtures/hsim/machines/shop_haas_vmc.machine.json"));
  if (!m.ok()) return nullptr;
  MachineFile f = std::move(m).value();
  if (Status st = attachControllerProfile(f, profile); !st.ok()) {
    testing::reportFailure(__FILE__, __LINE__, st.error().message);
    return nullptr;
  }
  auto d = machineDialect(f);
  if (!d.ok()) {
    testing::reportFailure(__FILE__, __LINE__, d.error().message);
    return nullptr;
  }
  return d.value();
}

}  // namespace

CAM_TEST(ProgramScanC6, CodesFollowTheDialect) {
  const auto d = relabelledShop();
  CAM_ASSERT(d != nullptr);
  const std::string program = "T2 M106\nG354 G43 H2 M03 S1000\nT3 M6\nG54 H3\nM30\n";
  const ProgramUsage u = scanProgramUsage(program, "", true, d.get());
  CAM_ASSERT(u.toolChanges.size() == 1);   // M106 is the tool change; M6 means nothing here
  CAM_EXPECT(u.toolChanges[0].line == 1 && u.toolChanges[0].value == 2);
  CAM_ASSERT(u.workOffsets.size() == 1);   // G354 selects G54; G54 is not a code of this dialect
  CAM_EXPECT(u.workOffsets[0].code == "G54" && u.workOffsets[0].line == 2);
  CAM_ASSERT(u.spindleStarts.size() == 1);
  CAM_EXPECT(u.spindleStarts[0].code == "M03" && u.spindleStarts[0].activeTool == 2 &&
             u.spindleStarts[0].toolChangeLine == 1);
  CAM_ASSERT(u.lengthOffsets.size() == 2);
  CAM_EXPECT(u.lengthOffsets[0].activeTool == 2);
  CAM_EXPECT(u.lengthOffsets[1].activeTool == 2);   // "T3 M6" changed nothing
  // Without a dialect no code is read (words and block-delete lines still are).
  const ProgramUsage none = scanProgramUsage(program, "", true, nullptr);
  CAM_EXPECT(none.toolChanges.empty() && none.workOffsets.empty() && none.spindleStarts.empty());
  CAM_EXPECT(none.toolCalls.size() == 2 && none.lengthOffsets.size() == 2);
}

CAM_TEST(ProgramScanC6, WorkOffsetCodesFromTheDialect) {
  const auto d = machineDialect(v4Of(testMachineText()));
  CAM_ASSERT(d.ok());
  const ProgramUsage u = scanProgramUsage("G154 P7\nG154 P0\nG112\nG55.5\nG54.1 P1\n", "O1", true, d.value().get());
  CAM_ASSERT(u.workOffsets.size() == 2);
  CAM_EXPECT(u.workOffsets[0].code == "G154 P7" && u.workOffsets[1].code == "G154 P3");
  CAM_ASSERT(u.problems.size() == 3);
  CAM_EXPECT(u.problems[0].line == 2 && u.problems[0].reason == "G154 needs P1..P99");
  CAM_EXPECT(u.problems[1].line == 4 &&
             u.problems[1].reason == "work offset code G55.5 is not in the controller profile: which offset it selects is not known");
  CAM_EXPECT(u.problems[2].line == 5);
}
