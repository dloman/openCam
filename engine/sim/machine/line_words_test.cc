// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
//
// RFC 0011 card C6: program lines get the meaning of their codes from the dialect, not from code
// numbers. A hand-built dialect that names length compensation G143 / G149 and the subprogram call
// M198: the machine model's questions (has("length.positive"), has("call.")) follow it.
#include <string>

#include "engine/sim/controller/dialect.h"
#include "engine/sim/machine/line_words.h"
#include "engine/testing/cam_test.h"

using namespace cam;
using namespace cam::sim::machine;
namespace ctl = ::cam::sim::controller;

namespace {

ctl::DialectCode code(char letter, int x10, std::string name, std::string behaviour) {
  ctl::DialectCode c;
  c.letter = letter;
  c.x10 = x10;
  c.code = std::move(name);
  c.behaviour = std::move(behaviour);
  return c;
}

ctl::Dialect relabelled() {
  ctl::Dialect d;
  d.id = "relabelled-test";
  ctl::Resolved letters;
  letters.value.kind = ctl::ParamValue::Kind::kText;
  letters.value.text = "GMNOTSFHDLXYZIJKRQP";
  d.lexical["letters"] = letters;
  d.gCodes[1430] = code('G', 1430, "G143", "length.positive");
  d.gCodes[1490] = code('G', 1490, "G149", "length.cancel");
  d.mCodes[1980] = code('M', 1980, "M198", "call.program");
  return d;
}

}  // namespace

CAM_TEST(LineWords, CodeMeaningsComeFromTheDialect) {
  const ctl::Dialect d = relabelled();
  auto b = parseBlockLine("G143 H2 Z25.", 7, true, "O1", {}, &d);
  CAM_ASSERT(b.ok() && b.value().has_value());
  const BlockWords& w = *b.value();
  CAM_EXPECT(w.has("length.positive") && !w.has("length.cancel"));
  CAM_ASSERT(w.find("length.positive") != nullptr);
  CAM_EXPECT(w.find("length.positive")->code == "G143");
  CAM_EXPECT(w.get('H') && *w.get('H') == 2.0);
  // G43 is not in this dialect: it means nothing here (the interpreter refuses it).
  auto g43 = parseBlockLine("G43 H2 Z25.", 8, true, "O1", {}, &d);
  CAM_ASSERT(g43.ok() && g43.value().has_value());
  CAM_EXPECT(g43.value()->codes.empty() && !g43.value()->has("length."));
  // A family name matches every behaviour of the family.
  auto call = parseBlockLine("M198 P1000", 9, true, "O1", {}, &d);
  CAM_ASSERT(call.ok() && call.value().has_value());
  CAM_EXPECT(call.value()->has("call.") && call.value()->has("call.program") && !call.value()->has("call.return"));
}

CAM_TEST(LineWords, NoDialectOrNoLettersReadsNothing) {
  // Fail closed: without the dialect's letters a line with words cannot be read.
  auto none = parseBlockLine("G1 X1.", 3, true, "O1", {}, nullptr);
  CAM_EXPECT(!none.ok());
  ctl::Dialect unsetLetters = relabelled();
  unsetLetters.lexical.erase("letters");
  auto unset = parseBlockLine("G1 X1.", 3, true, "O1", {}, &unsetLetters);
  CAM_ASSERT(!unset.ok());
  CAM_EXPECT(unset.error().message == "O1 line 3: the controller profile's block letters are not set (lexical letters)");
  // Lines without words still read (blank, comment, '%').
  auto blank = parseBlockLine("(only a comment)", 4, true, "O1", {}, nullptr);
  CAM_ASSERT(blank.ok());
  CAM_EXPECT(!blank.value().has_value());
  // Letters the dialect does not list are refused as before.
  const ctl::Dialect d = relabelled();
  auto bad = parseBlockLine("G1 E1.", 5, true, "O1", {}, &d);
  CAM_ASSERT(!bad.ok());
  CAM_EXPECT(bad.error().message == "O1 line 5: unsupported word 'E'");
}
