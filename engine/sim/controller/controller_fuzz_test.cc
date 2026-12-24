// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
//
// Fuzz tests of the hsim.controller/1 reader and of compile() (RFC 0011 section 7), fixed seeds so
// every run is the same: mutated Haas and K1 profile texts (bytes deleted, inserted, replaced,
// lines duplicated or dropped, values swapped for other JSON values), random JSON documents, and
// random setting values. Expected: no crash; an error always starts "controller: " and names a
// field; reading the same text twice gives the same result; a text that reads writes canonical
// text that reads back to the same profile; compile() is deterministic.
#include <cstdint>
#include <string>
#include <vector>

#include "engine/sim/controller/controller_profile.h"
#include "engine/sim/controller/controller_test_data.h"
#include "engine/sim/controller/dialect.h"
#include "engine/testing/cam_test.h"

using namespace cam;
using namespace cam::sim::controller;

namespace {

void fail(const std::string& m) { ::cam::testing::reportFailure(__FILE__, __LINE__, m); }

struct Rng {
  std::uint64_t s;
  std::uint64_t next() {
    s ^= s << 13;
    s ^= s >> 7;
    s ^= s << 17;
    return s;
  }
  std::size_t below(std::size_t n) { return n == 0 ? 0 : static_cast<std::size_t>(next() % n); }
};

const std::vector<std::string> kTokens = {
    "\"unset\"", "true",  "false", "null", "0",    "-1",    "1e309", "1.5",   "[]",      "{}",       "[1, 2]",
    "[2, 1]",    "\"\"",  "\"G0\"", "\"G00\"", "{\"setting\": \"x\"}", "{\"setting\": \"block_delete\"}",
    "\"motion.arc\"", "\"refuse\"", "[\"G80 G0\"]", "\"G154 P{n}\"", "\"\\u0000\"", "\"\\ud800\"", "9007199254740993"};

std::string mutate(std::string text, Rng& r) {
  const int edits = 1 + static_cast<int>(r.below(3));
  for (int e = 0; e < edits && !text.empty(); ++e) {
    const std::size_t at = r.below(text.size());
    switch (r.below(7)) {
      case 0: text.erase(at, 1 + r.below(8)); break;
      case 1: text.insert(at, 1, static_cast<char>(r.below(128))); break;
      case 2: text[at] = "{}[]\":,0123456789abcGMunset-. \n\\"[r.below(33)]; break;
      case 3: {  // duplicate a line
        const std::size_t b = text.rfind('\n', at), end = text.find('\n', at);
        if (b != std::string::npos && end != std::string::npos) text.insert(end, text.substr(b, end - b));
        break;
      }
      case 4: {  // drop a line
        const std::size_t b = text.rfind('\n', at), end = text.find('\n', at);
        if (b != std::string::npos && end != std::string::npos) text.erase(b, end - b);
        break;
      }
      case 5: {  // replace the value after a ':' with another JSON value
        const std::size_t colon = text.find(": ", at);
        if (colon == std::string::npos) break;
        const std::size_t start = colon + 2;
        std::size_t end = start;
        int depth = 0;
        bool str = false;
        for (; end < text.size(); ++end) {
          const char c = text[end];
          if (str) {
            if (c == '\\') ++end;
            else if (c == '"') str = false;
            continue;
          }
          if (c == '"') str = true;
          else if (c == '[' || c == '{') ++depth;
          else if (c == ']' || c == '}') {
            if (depth == 0) break;
            --depth;
          } else if (c == ',' && depth == 0) break;
        }
        text.replace(start, end - start, kTokens[r.below(kTokens.size())]);
        break;
      }
      default: text.resize(at); break;  // truncate
    }
  }
  return text;
}

void checkOne(const std::string& text, const SettingValues& settings, int* readOk) {
  auto a = readControllerProfile(text);
  auto b = readControllerProfile(text);
  if (a.ok() != b.ok()) {
    fail("reading the same text twice gave different results");
    return;
  }
  if (!a.ok()) {
    if (a.error().message.rfind("controller: ", 0) != 0) fail("error without the 'controller: ' prefix: " + a.error().message);
    if (a.error().message != b.error().message) fail("non-deterministic error: " + a.error().message);
    return;
  }
  ++*readOk;
  const std::string out = writeControllerProfile(a.value());
  auto again = readControllerProfile(out);
  if (!again.ok() || !(again.value() == a.value())) {
    fail("written text does not read back to the same profile" + (again.ok() ? std::string() : ": " + again.error().message));
    return;
  }
  auto d1 = compile(a.value(), settings);
  auto d2 = compile(a.value(), settings);
  if (d1.ok() != d2.ok() || (d1.ok() && !(d1.value() == d2.value())))
    fail("compile() is not deterministic");
}

std::string randomJson(Rng& r, int depth) {
  static const std::vector<std::string> keys = {"schema", "id", "name", "placeholder", "sources", "lexical", "power_up",
                                                "registers", "settings", "codes", "behaviour", "setting", "type",
                                                "values", "G0", "M6", "h", "work_offsets", "letters", "x"};
  switch (depth > 3 ? r.below(4) : r.below(6)) {
    case 0: return kTokens[r.below(kTokens.size())];
    case 1: return "\"hsim.controller/1\"";
    case 2: return std::to_string(static_cast<long long>(r.below(400)) - 100);
    case 3: return "\"" + keys[r.below(keys.size())] + "\"";
    case 4: {
      std::string s = "[";
      for (std::size_t i = 0, n = r.below(4); i < n; ++i) s += (i ? ", " : "") + randomJson(r, depth + 1);
      return s + "]";
    }
    default: {
      std::string s = "{";
      for (std::size_t i = 0, n = r.below(6); i < n; ++i)
        s += (i ? ", \"" : "\"") + keys[r.below(keys.size())] + "\": " + randomJson(r, depth + 1);
      return s + "}";
    }
  }
}

}  // namespace

CAM_TEST(ControllerFuzz, MutatedProfiles) {
  Rng r{20261223};
  const std::string haas = testdata::haasText();
  const std::string k1 = testdata::k1Text();
  const SettingValues settings = testdata::shopHaasSettings();
  int readOk = 0;
  const int n = 3000;
  for (int i = 0; i < n; ++i) checkOne(mutate(i % 4 == 3 ? k1 : haas, r), settings, &readOk);
  // Most single edits break the file; some (inside a note, a free text, whitespace) do not.
  CAM_EXPECT(readOk > 0);
  CAM_EXPECT(readOk < n);
}

CAM_TEST(ControllerFuzz, RandomDocuments) {
  Rng r{7};
  int readOk = 0;
  for (int i = 0; i < 3000; ++i) checkOne(randomJson(r, 0), {}, &readOk);
  CAM_EXPECT(readOk == 0);  // a random document is never a valid profile
}

CAM_TEST(ControllerFuzz, RandomSettingValues) {
  Rng r{99};
  auto p = readControllerProfile(testdata::haasText());
  CAM_ASSERT(p.ok());
  const std::vector<SettingValue> values = {SettingValue::unset(),        SettingValue::of(true),
                                            SettingValue::of(false),      SettingValue::of(0.0),
                                            SettingValue::of(-1.0),       SettingValue::of(0.5),
                                            SettingValue::of(4.0),        SettingValue::of(1e9),
                                            SettingValue::of(std::string("on")), SettingValue::of(std::string("either")),
                                            SettingValue::of(std::string("inch")), SettingValue::of(std::string(""))};
  int ok = 0;
  for (int i = 0; i < 2000; ++i) {
    SettingValues s = testdata::shopHaasSettings();
    for (int k = 0, edits = 1 + static_cast<int>(r.below(3)); k < edits; ++k) {
      auto it = s.begin();
      std::advance(it, static_cast<long>(r.below(s.size())));
      if (r.below(10) == 0) s.erase(it);
      else it->second = values[r.below(values.size())];
    }
    auto a = compile(p.value(), s);
    auto b = compile(p.value(), s);
    if (a.ok() != b.ok() || (a.ok() && !(a.value() == b.value())) || (!a.ok() && a.error().message != b.error().message))
      fail("compile() is not deterministic");
    if (!a.ok() && a.error().message.rfind("controller_settings.", 0) != 0) fail("error does not name the field: " + a.error().message);
    ok += a.ok();
  }
  CAM_EXPECT(ok > 0);
}
