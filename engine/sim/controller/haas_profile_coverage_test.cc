// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
//
// The Haas classic profile (controllers/haas_classic.controller.json) describes exactly the
// dialect the interpreter (engine/sim/interp) accepts today, so card C3 can reproduce today's
// behaviour from it. The interpreter's side is PROBED from the interpreter itself, not copied from
// its source, so the two cannot drift silently:
// - every G code G0-G999.9 and M code M0-M999 alone in a block, on a 3-axis machine and with an A
//   axis: refused with the generic "unsupported G/M code" message <=> not listed (or listed as a
//   refusal that applies to rotary machines only, on the 3-axis machine); refused as an unsupported
//   code with another message <=> a "refuse" entry whose reason is that message, word for word;
//   anything else (accepted, or refused for a reason other than the code) <=> listed with a
//   catalogue behaviour;
// - every letter A-Z: unsupported word <=> not in lexical.letters (A with an A axis: rotary_letters);
// - every ordered pair of listed G codes in one block: "same modal group" refusal <=> same compiled
//   group and not a listed exception; "more than one of G04/..." <=> both non-modal;
// - the power-up state: a lone "X0." block is a rapid in the power-up work offset, absolute.
// The interpreter runs the profile compiled with the interpreter tests' settings (test_dialect.h).
#include <cstdio>
#include <set>
#include <string>

#include "engine/sim/controller/controller_test_data.h"
#include "engine/sim/controller/dialect.h"
#include "engine/sim/interp/gcode_interpreter.h"
#include "engine/sim/interp/test_dialect.h"
#include "engine/testing/cam_test.h"

using namespace cam;
using namespace cam::sim::controller;

namespace {

void fail(const std::string& m) { ::cam::testing::reportFailure(__FILE__, __LINE__, m); }

const Dialect& haas() {
  static const Dialect d = [] {
    auto p = readControllerProfile(testdata::haasText());
    if (!p.ok()) fail(p.error().message);
    auto c = compile(p.ok() ? p.value() : ControllerProfile{}, testdata::shopHaasSettings());
    if (!c.ok()) fail(c.error().message);
    return c.ok() ? c.value() : Dialect{};
  }();
  return d;
}

struct Outcome {
  bool ok = false;
  sim::RefusalKind kind = sim::RefusalKind::kNone;
  std::string message;  // without "line 1: "
};

Outcome run(const std::string& block, const sim::InterpOptions& options) {
  sim::InterpFailure failure;
  auto r = sim::interpret(block + "\n", options, &failure);
  Outcome o;
  o.ok = r.ok();
  if (!r.ok()) {
    o.kind = failure.kind;
    o.message = r.error().message.rfind("line 1: ", 0) == 0 ? r.error().message.substr(8) : r.error().message;
  }
  return o;
}

// Checks one code against the profile on a machine with or without rotary axes.
void checkCode(char letter, int x10, const sim::InterpOptions& options, bool rotary) {
  const std::string name = codeName(letter, x10);
  const Outcome o = run(name, options);
  const bool generic = !o.ok && o.kind == sim::RefusalKind::kUnsupportedCode &&
                       o.message == std::string("unsupported ") + (letter == 'G' ? "G" : "M") + " code " + name;
  const DialectCode* e = haas().find(letter, x10 / 10.0);
  const bool refuse = e && e->behaviour == "refuse";
  const bool rotaryOnly = refuse && e->params.count("applies") && e->params.at("applies").value.text == "rotary_machines";
  const std::string where = std::string(rotary ? " (A axis)" : " (3-axis)");
  if (generic) {
    if (e && !(rotaryOnly && !rotary)) fail(name + where + ": the interpreter does not know it, the profile lists it");
    return;
  }
  if (!e) {
    fail(name + where + ": the interpreter accepts it (or refuses it specifically: '" + o.message +
         "'), the profile does not list it");
    return;
  }
  if (!o.ok && o.kind == sim::RefusalKind::kUnsupportedCode) {
    if (!refuse) fail(name + where + ": the interpreter refuses it ('" + o.message + "'), the profile says " + e->behaviour);
    else if (e->params.at("reason").value.text != o.message)
      fail(name + where + ": reason differs:\n  profile:     " + e->params.at("reason").value.text +
           "\n  interpreter: " + o.message);
    return;
  }
  if (refuse || e->behaviour == "unset") fail(name + where + ": the interpreter accepts it, the profile says " + e->behaviour);
}

}  // namespace

CAM_TEST(HaasProfileCoverage, EveryCodeMatchesTheInterpreter) {
  CAM_ASSERT(!haas().gCodes.empty());
  sim::InterpOptions threeAxis = sim::testdialect::haasTestOptions();
  sim::InterpOptions rotary = sim::testdialect::haasTestOptions();
  rotary.rotaryAxes["A"] = sim::RotaryAxisOptions{};
  int listed = 0;
  for (const auto* options : {&threeAxis, &rotary}) {
    for (int g = 0; g < 10000; ++g) checkCode('G', g, *options, options == &rotary);
    for (int m = 0; m < 1000; ++m) checkCode('M', m * 10, *options, options == &rotary);
  }
  for (const auto& [x, e] : haas().gCodes) listed += e.behaviour != "refuse";
  for (const auto& [x, e] : haas().mCodes) listed += e.behaviour != "refuse";
  std::printf("  Haas profile: %d accepted codes, %zu G and %zu M entries\n", listed, haas().gCodes.size(),
              haas().mCodes.size());
  // Codes outside the probed range would not be checked.
  for (const auto& [x, e] : haas().gCodes) CAM_EXPECT(x < 10000);
  for (const auto& [x, e] : haas().mCodes) CAM_EXPECT(x < 10000 && x % 10 == 0);
}

CAM_TEST(HaasProfileCoverage, LettersMatchTheInterpreter) {
  const std::string letters = haas().lexical.at("letters").value.text;
  sim::InterpOptions rotary = sim::testdialect::haasTestOptions();
  rotary.rotaryAxes["A"] = sim::RotaryAxisOptions{};
  for (char c = 'A'; c <= 'Z'; ++c) {
    const Outcome o = run(std::string(1, c) + "0.", sim::testdialect::haasTestOptions());
    const bool unread = !o.ok && o.kind == sim::RefusalKind::kUnsupportedWord;
    const bool listed = letters.find(c) != std::string::npos;
    if (unread == listed) fail(std::string("letter ") + c + ": interpreter " + (unread ? "refuses" : "reads") +
                               " it, the profile " + (listed ? "lists" : "does not list") + " it");
  }
  // A rotary axis address is read only on a machine that has it.
  CAM_EXPECT(haas().lexical.at("rotary_letters").value.text == "machine_rotary_axes");
  CAM_EXPECT(run("A0.", rotary).kind != sim::RefusalKind::kUnsupportedWord);
  CAM_EXPECT(run("A0.", sim::testdialect::haasTestOptions()).kind == sim::RefusalKind::kUnsupportedWord);
  // Length words without a decimal point are refused; F without one is a warning.
  CAM_EXPECT(haas().lexical.at("length_letters").value.text == "XYZIJKRQ");
  CAM_EXPECT(run("X1", sim::testdialect::haasTestOptions()).kind == sim::RefusalKind::kCannotVerify);
  CAM_EXPECT(run("X1.", sim::testdialect::haasTestOptions()).ok);
  CAM_EXPECT(run("A1", rotary).kind == sim::RefusalKind::kCannotVerify);
  // One M code per block.
  CAM_EXPECT(haas().lexical.at("m_codes_per_block").value.number == 1);
  CAM_EXPECT(run("M8 M9", sim::testdialect::haasTestOptions()).kind == sim::RefusalKind::kControlAlarm);
}

CAM_TEST(HaasProfileCoverage, ModalGroupsAndNonModalCodesMatchTheInterpreter) {
  sim::InterpOptions options = sim::testdialect::haasTestOptions();
  options.allowInchPrograms = true;  // G20 alone would refuse before a second code is read
  std::set<std::pair<std::string, std::string>> exceptions;
  for (const std::string& pair : haas().lexical.at("group_conflict_exceptions").value.list)
    exceptions.insert({pair.substr(0, pair.find(' ')), pair.substr(pair.find(' ') + 1)});
  int conflicts = 0;
  for (const auto& [xa, a] : haas().gCodes) {
    if (a.behaviour == "refuse") continue;  // refused when read: the second code is never reached
    for (const auto& [xb, b] : haas().gCodes) {
      if (xa == xb) continue;
      const Outcome o = run(a.code + " " + b.code, options);
      const bool groupConflict = !o.ok && o.message.find("are in the same modal group") != std::string::npos;
      const bool expected = !a.group.empty() && a.group == b.group && !exceptions.count({a.code, b.code}) &&
                            !(b.behaviour == "refuse" && b.group.empty());
      if (groupConflict != expected)
        fail(a.code + " " + b.code + ": interpreter " + (groupConflict ? "finds" : "does not find") +
             " a modal group conflict; profile groups '" + a.group + "' and '" + b.group + "'" +
             (o.ok ? "" : " (" + o.message + ")"));
      conflicts += groupConflict;
      if (a.group.empty() && b.group.empty() && b.behaviour != "refuse") {
        const bool nonModal = !o.ok && o.message.find("more than one of G04/G10") != std::string::npos;
        if (nonModal != (a.nonModal && b.nonModal))
          fail(a.code + " " + b.code + ": non-modal rule differs (interpreter: " + (o.ok ? "ok" : o.message) + ")");
      }
    }
  }
  CAM_EXPECT(conflicts > 100);
}

CAM_TEST(HaasProfileCoverage, PowerUpMatchesTheInterpreter) {
  sim::InterpFailure failure;
  auto r = sim::interpret("X0.\n", sim::testdialect::haasTestOptions(), &failure);
  CAM_ASSERT(r.ok());
  CAM_ASSERT(r.value().motions.size() == 1);
  const sim::Motion& m = r.value().motions[0];
  CAM_EXPECT(haas().powerUpBehaviours.at("motion") == "motion.rapid" && m.kind == sim::MotionKind::kRapid);
  CAM_EXPECT(haas().powerUp.at("work_offset").value.text == m.wcs);
  CAM_EXPECT(haas().powerUpBehaviours.at("distance") == "distance.absolute" && !m.incremental);
  CAM_EXPECT(haas().powerUpBehaviours.at("length") == "length.cancel" && !m.lengthComp);
  CAM_EXPECT(haas().powerUpBehaviours.at("comp") == "comp.cancel" && !m.cutterComp);
  // G98 at power-up: a G99 block changes it, so a G98 block alone must change nothing observable;
  // the plane: an arc without a plane code is in XY.
  auto arc = sim::interpret("G0 X0. Y0. Z0.\nG2 X10. Y0. I5. J0. F100.\n", sim::testdialect::haasTestOptions(), &failure);
  CAM_ASSERT(arc.ok());
  CAM_EXPECT(haas().powerUpBehaviours.at("plane") == "plane.xy" && arc.value().motions.back().plane == Plane::kXY);
  // Power-up units come from the setting (inch for the shop's control): G21 is then a mismatch.
  const sim::InterpOptions inch = sim::testdialect::haasTestOptions({{"power_up_units", sim::testdialect::setting("inch")}});
  CAM_EXPECT(haas().powerUp.at("units").setting == "power_up_units");
  CAM_EXPECT(run("G21", inch).kind == sim::RefusalKind::kUnitsMismatch);
}
