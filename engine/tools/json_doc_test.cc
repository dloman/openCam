// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
#include "engine/tools/json_doc.h"

#include "engine/testing/cam_test.h"

namespace cam::tools::json {
namespace {

CAM_TEST(JsonDoc, ParsesValues) {
  auto r = parse(R"({"a": 1.5, "b": [true, false, null], "c": "x\"\u00e9\ud83d\ude00", "d": -2e3})");
  CAM_ASSERT(r.ok());
  const Node& n = r.value();
  CAM_ASSERT(n.isObject());
  CAM_EXPECT(n.find("a")->number() == 1.5);
  CAM_EXPECT(n.find("b")->elements().size() == 3);
  CAM_EXPECT(n.find("b")->elements()[0].boolean());
  CAM_EXPECT(n.find("b")->elements()[2].isNull());
  CAM_EXPECT(n.find("c")->string() == "x\"\xC3\xA9\xF0\x9F\x98\x80");
  CAM_EXPECT(n.find("d")->number() == -2000.0);
  CAM_EXPECT(n.find("missing") == nullptr);
}

CAM_TEST(JsonDoc, RejectsMalformed) {
  const char* bad[] = {"",          "{",          "[1,]",      "{\"a\":1,}", "{\"a\":1 \"b\":2}",
                       "01",        "1.",         ".5",        "+1",         "nan",
                       "\"\\x\"",   "\"a\nb\"",   "[1] 2",     "{\"a\":1,\"a\":2}",
                       "\"\\ud800\""};
  for (const char* text : bad) {
    auto r = parse(text);
    CAM_EXPECT(!r.ok());
    if (!r.ok()) CAM_EXPECT(r.error().code == ErrorCode::kParse);
  }
}

CAM_TEST(JsonDoc, ErrorNamesLine) {
  auto r = parse("{\n\"a\": 1,\n\"b\": tru\n}");
  CAM_ASSERT(!r.ok());
  CAM_EXPECT(r.error().message.find("line 3") != std::string::npos);
}

CAM_TEST(JsonDoc, ReportsUnreadPathsInFileOrder) {
  auto r = parse(R"({"z": 1, "a": {"x": 1, "y": [1, {"k": 2, "j": 3}]}, "m": {}})");
  CAM_ASSERT(r.ok());
  const Node& n = r.value();
  const Node* a = n.find("a");
  a->find("x")->number();
  const auto& y = a->find("y")->elements();
  y[1].find("k")->number();
  std::vector<std::string> out;
  n.unread("", out);
  const std::vector<std::string> want = {"z", "a.y[0]", "a.y[1].j", "m"};
  CAM_EXPECT(out == want);

  n.markAllRead();
  out.clear();
  n.unread("", out);
  CAM_EXPECT(out.empty());
}

}  // namespace
}  // namespace cam::tools::json
