// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
#include <sstream>

#include "engine/cldata/json.h"
#include "engine/cldata/jsonl_codec.h"
#include "engine/fixtures/fixtures.h"
#include "engine/testing/cam_test.h"

using namespace cam;
using namespace cam::cldata;

namespace {
std::string serialize(const Stream& s) {
  std::ostringstream os;
  JsonLinesCodec c;
  (void)c.write(s, os);
  return os.str();
}
}  // namespace

CAM_TEST(JsonLinesCodec, RoundTripAllFixtures) {
  JsonLinesCodec codec;
  for (const auto& s : {fixtures::clSimpleContour(), fixtures::clDrillCycle(), fixtures::clHelixRamp(),
                        fixtures::clTwoTools()}) {
    const std::string text = serialize(s);
    std::istringstream is(text);
    auto back = codec.read(is);
    CAM_ASSERT(back.ok());
    CAM_EXPECT(back.value().size() == s.size());
    CAM_EXPECT(serialize(back.value()) == text);  // lossless and deterministic
    CAM_EXPECT(validate(back.value()).ok());
  }
}

CAM_TEST(JsonLinesCodec, FieldsSurviveExactly) {
  Stream s = fixtures::clDrillCycle();
  std::istringstream is(serialize(s));
  auto back = JsonLinesCodec().read(is);
  CAM_ASSERT(back.ok());
  const auto* c = std::get_if<Cycle>(&back.value()[6]);
  CAM_ASSERT(c != nullptr);
  CAM_EXPECT(c->type == CycleType::kPeckFull && c->peck == 3.0 && c->bottomZ == -18.0);
  CAM_EXPECT(c->points.size() == 4 && c->points[2].x == 85.0 && c->points[2].y == 45.0);
  CAM_EXPECT(!c->returnToClearance);
  const auto* tc = std::get_if<ToolChange>(&back.value()[2]);
  CAM_ASSERT(tc != nullptr);
  CAM_EXPECT(tc->cutter.diameter == 6.8 && tc->cutter.shape == CutterShape::kDrill);
  CAM_EXPECT(tc->cutter.tipAngle == fixtures::drill6_8().assembly.cutter.tipAngle);  // irrational, exact
}

CAM_TEST(JsonLinesCodec, NumbersRoundTripShortest) {
  for (double d : {0.1, 1.0 / 3.0, -2.5, 1e-300, 123456789.125, 9549.0}) {
    auto v = json::parse(json::formatNumber(d));
    CAM_ASSERT(v.ok());
    CAM_EXPECT(v.value().number() == d);
  }
  CAM_EXPECT(json::formatNumber(0.1) == "0.1");
  CAM_EXPECT(json::formatNumber(-0.0) == "0");
}

CAM_TEST(JsonLinesCodec, StringEscapes) {
  Stream s{ProgramStart{"1", "quote \" backslash \\ tab \t newline \n", true}, ProgramEnd{}};
  std::istringstream is(serialize(s));
  auto back = JsonLinesCodec().read(is);
  CAM_ASSERT(back.ok());
  CAM_EXPECT(std::get<ProgramStart>(back.value()[0]).comment == "quote \" backslash \\ tab \t newline \n");
}

CAM_TEST(JsonLinesCodec, ErrorsNameTheLine) {
  std::istringstream bad("{\"t\":\"cldata\",\"version\":1}\n{\"t\":\"rapid\",\"to\":[1,2]}\n");
  auto r = JsonLinesCodec().read(bad);
  CAM_ASSERT(!r.ok());
  CAM_EXPECT(r.error().code == ErrorCode::kParse);
  CAM_EXPECT(r.error().message.find("line 2") != std::string::npos);
  CAM_EXPECT(r.error().message.find("'to'") != std::string::npos);

  std::istringstream noHeader("{\"t\":\"rapid\",\"to\":[1,2,3]}\n");
  CAM_EXPECT(!JsonLinesCodec().read(noHeader).ok());

  std::istringstream future("{\"t\":\"cldata\",\"version\":99}\n");
  auto f = JsonLinesCodec().read(future);
  CAM_EXPECT(!f.ok() && f.error().code == ErrorCode::kUnsupported);

  std::istringstream unknown("{\"t\":\"cldata\",\"version\":1}\n{\"t\":\"teleport\"}\n");
  CAM_EXPECT(!JsonLinesCodec().read(unknown).ok());

  std::istringstream garbage("{\"t\":\"cldata\",\"version\":1}\n{not json\n");
  CAM_EXPECT(!JsonLinesCodec().read(garbage).ok());
}

CAM_TEST(JsonLinesCodec, ToleratesCrlfAndBlankLines) {
  std::istringstream is("{\"t\":\"cldata\",\"version\":1}\r\n\r\n{\"t\":\"program_start\",\"comment\":\"\",\"metric\":true,\"name\":\"7\"}\r\n{\"t\":\"program_end\"}\r\n");
  auto r = JsonLinesCodec().read(is);
  CAM_ASSERT(r.ok());
  CAM_EXPECT(r.value().size() == 2);
}

CAM_TEST(JsonLinesCodec, BadCutterFieldIsNamed) {
  std::istringstream is("{\"t\":\"cldata\",\"version\":1}\n{\"t\":\"tool_change\",\"number\":1,\"h\":1,\"d\":1,\"desc\":\"x\",\"cutter\":{\"shape\":\"flat\"}}\n");
  auto r = JsonLinesCodec().read(is);
  CAM_ASSERT(!r.ok());
  CAM_EXPECT(r.error().message.find("cutter: field 'diameter'") != std::string::npos);
}

CAM_TEST(Json, ParserRejectsDeepNesting) {
  std::string deep(100, '[');
  deep += std::string(100, ']');
  CAM_EXPECT(!json::parse(deep).ok());
}
