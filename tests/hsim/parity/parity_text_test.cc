// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
//
// The parity text helpers: message masking changes message tokens only, the machine-dump tagger
// tags exactly the message strings, and the JSON layout keeps scalars unchanged.
#include "tests/hsim/parity/parity_text.h"

#include "engine/testing/cam_test.h"

using namespace cam::hsim::parity;

CAM_TEST(ParityText, MaskChangesMessageTokensOnly) {
  const std::string a = Line("prerun").t("unknown_tool").i(6).m("line 6: T9 is \"not\" in the table").str();
  const std::string b = Line("prerun").t("unknown_tool").i(6).m("reworded").str();
  const std::string c = Line("prerun").t("unknown_tool").i(7).m("line 6: T9 is \"not\" in the table").str();
  CAM_EXPECT(a != b);
  CAM_EXPECT(maskMessages(a) == maskMessages(b));
  CAM_EXPECT(maskMessages(a) != maskMessages(c));  // the line is not message text
  CAM_EXPECT(maskMessages(a) == "prerun \"unknown_tool\" 6 msg\"*\"\n");
  // A plain string that happens to contain msg" is not a token unless written as one.
  CAM_EXPECT(maskMessages(Line("x").t("a").str()) == "x \"a\"\n");
}

CAM_TEST(ParityText, LineWritesExactDoubles) {
  CAM_EXPECT(Line("v").d(0.1).d(-0.0).str() == "v 0x1.999999999999ap-4 -0x0p+0\n");
  CAM_EXPECT(Line("v").d(0.0 / 0.0 * 0.0).str().find("nan") != std::string::npos);
}

CAM_TEST(ParityText, MachineDumpTagging) {
  const std::string dump =
      "status \"verified\" interpreted 2\n"
      "issue \"near_miss\" \"warning\" \"\" 5 1 bodies \"a b\" snapshot \"\" message \"too \\\"close\\\"\"\n"
      "assume \"G28 returns\"\n"
      "event 6 \"\" 3 0 0 nan nan \"G187 P1 accepted\"\n"
      "event 5 \"\" 3 0 0 nan nan \"M08\"\n"
      "warning \"no M30\"\n";
  const std::string tagged = tagMachineDump(dump, 6);
  CAM_EXPECT(tagged ==
             "status \"verified\" interpreted 2\n"
             "issue \"near_miss\" \"warning\" \"\" 5 1 bodies \"a b\" snapshot \"\" message msg\"too \\\"close\\\"\"\n"
             "assume msg\"G28 returns\"\n"
             "event 6 \"\" 3 0 0 nan nan msg\"G187 P1 accepted\"\n"
             "event 5 \"\" 3 0 0 nan nan \"M08\"\n"
             "warning msg\"no M30\"\n");
}

CAM_TEST(ParityText, JsonLayout) {
  const std::set<std::string, std::less<>> keys = {"message", "notes"};
  const std::string out =
      layoutJson("{\"a\":1.50,\"b\":[1,2,3],\"c\":[{\"message\":\"m\",\"k\":\"x\"}],\"notes\":[\"n1\",\"n2\"],"
                 "\"e\":{},\"f\":[]}",
                 keys);
  CAM_EXPECT(out ==
             "{\n"
             "  \"a\": 1.50,\n"
             "  \"b\": [1, 2, 3],\n"
             "  \"c\": [\n"
             "    {\n"
             "      \"message\": msg\"m\",\n"
             "      \"k\": \"x\"\n"
             "    }\n"
             "  ],\n"
             "  \"notes\": [msg\"n1\", msg\"n2\"],\n"
             "  \"e\": {},\n"
             "  \"f\": []\n"
             "}\n");
  CAM_EXPECT(layoutJson("{\"a\":", keys).rfind("invalid JSON", 0) == 0);
}

CAM_TEST(ParityText, FirstDifferences) {
  CAM_EXPECT(firstDifferences("a\nb\n", "a\nb\n").empty());
  const std::string r = firstDifferences("a\nb\n", "a\nc\n");
  CAM_EXPECT(r.find("line 2:") != std::string::npos);
  CAM_EXPECT(r.find("expected: b") != std::string::npos);
  CAM_EXPECT(!firstDifferences("a\n", "a").empty());
  CAM_EXPECT(fnv1a64("") == "cbf29ce484222325");
}
