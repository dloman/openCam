// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
#include "engine/tools/tool_library_file.h"

#include <cmath>
#include <string>

#include "engine/fakes/fake_tool_library.h"
#include "engine/fixtures/fixtures.h"
#include "engine/testing/cam_test.h"
#include "engine/testing/data_file.h"
#include "engine/types/units.h"

namespace cam::tools {
namespace {

void expectSameTool(const Tool& a, const Tool& b) {
  CAM_EXPECT(a.id == b.id);
  CAM_EXPECT(a.description == b.description);
  CAM_EXPECT(a.number == b.number);
  CAM_EXPECT(a.lengthOffset == b.lengthOffset);
  CAM_EXPECT(a.diameterOffset == b.diameterOffset);
  const Cutter &x = a.assembly.cutter, &y = b.assembly.cutter;
  CAM_EXPECT(x.shape == y.shape);
  CAM_EXPECT(x.diameter == y.diameter);
  CAM_EXPECT(x.cornerRadius == y.cornerRadius);
  CAM_EXPECT(x.tipDiameter == y.tipDiameter);
  CAM_EXPECT_NEAR(x.tipAngle, y.tipAngle, 1e-12);
  CAM_EXPECT(x.fluteLength == y.fluteLength);
  CAM_EXPECT(x.shoulderLength == y.shoulderLength);
  CAM_EXPECT(x.shankDiameter == y.shankDiameter);
  CAM_EXPECT(x.overallLength == y.overallLength);
  CAM_EXPECT(x.flutes == y.flutes);
  CAM_EXPECT(x.threadPitch == y.threadPitch);
  CAM_EXPECT(a.assembly.holder.name == b.assembly.holder.name);
  CAM_ASSERT(a.assembly.holder.profile.size() == b.assembly.holder.profile.size());
  for (std::size_t i = 0; i < a.assembly.holder.profile.size(); ++i) {
    CAM_EXPECT(a.assembly.holder.profile[i].x == b.assembly.holder.profile[i].x);
    CAM_EXPECT(a.assembly.holder.profile[i].y == b.assembly.holder.profile[i].y);
  }
  CAM_EXPECT(a.assembly.stickOut == b.assembly.stickOut);
  CAM_EXPECT(a.assembly.gaugeLength == b.assembly.gaugeLength);
  CAM_ASSERT(a.cuttingData.size() == b.cuttingData.size());
  for (std::size_t i = 0; i < a.cuttingData.size(); ++i) {
    const CuttingData &p = a.cuttingData[i], &q = b.cuttingData[i];
    CAM_EXPECT(p.materialGroup == q.materialGroup);
    CAM_EXPECT(p.surfaceSpeed == q.surfaceSpeed);
    CAM_EXPECT(p.feedPerTooth == q.feedPerTooth);
    CAM_EXPECT(p.feedPerRev == q.feedPerRev);
    CAM_EXPECT(p.maxRadialRatio == q.maxRadialRatio);
    CAM_EXPECT(p.maxAxialRatio == q.maxAxialRatio);
    CAM_EXPECT(p.coolant == q.coolant);
  }
}

std::vector<Tool> fixtureTools() {
  return {fixtures::tapM8x1_25(), fixtures::flatEndMill10(), fixtures::drill6_8(),
          fixtures::spotDrill10()};
}

// Error code and message of a parse that must fail.
void expectParseError(const std::string& text, ErrorCode code, const std::string& fragment) {
  auto r = parseToolLibrary(text);
  CAM_ASSERT(!r.ok());
  CAM_EXPECT(r.error().code == code);
  if (r.error().message.find(fragment) == std::string::npos)
    ::cam::testing::reportFailure(__FILE__, __LINE__,
                                  "message \"" + r.error().message + "\" lacks \"" + fragment + "\"");
}

CAM_TEST(ToolLibraryFile, LoadsBasicToolsFixture) {
  auto lib = FileToolLibrary::load(::cam::testing::dataFilePath("fixtures/tools/basic_tools.json"));
  CAM_ASSERT(lib.ok());
  const auto tools = lib->list();
  CAM_ASSERT(tools.size() == 4);
  // Sorted by id, the same order as the fake library.
  const auto fake = fakes::FakeToolLibrary().list();
  for (std::size_t i = 0; i < tools.size(); ++i) CAM_EXPECT(tools[i].id == fake[i].id);

  // Every field the draft file carries matches the C++ fixtures.
  for (const Tool& want : fixtureTools()) {
    auto got = lib->get(want.id);
    CAM_ASSERT(got.ok());
    const Cutter &g = got->assembly.cutter, &w = want.assembly.cutter;
    CAM_EXPECT(got->description == want.description);
    CAM_EXPECT(got->number == want.number);
    CAM_EXPECT(got->lengthOffset == want.lengthOffset);
    CAM_EXPECT(got->diameterOffset == want.diameterOffset);
    CAM_EXPECT(g.shape == w.shape);
    CAM_EXPECT(g.diameter == w.diameter);
    CAM_EXPECT(g.flutes == w.flutes);
    CAM_EXPECT_NEAR(g.tipAngle, w.tipAngle, 1e-12);
    CAM_EXPECT(g.threadPitch == w.threadPitch);
    CAM_EXPECT(got->assembly.stickOut == want.assembly.stickOut);
    CAM_ASSERT(got->cuttingData.size() == 1);
    const CuttingData &gc = got->cuttingData[0], &wc = want.cuttingData[0];
    CAM_EXPECT(gc.materialGroup == wc.materialGroup);
    CAM_EXPECT(gc.surfaceSpeed == wc.surfaceSpeed);
    CAM_EXPECT(gc.feedPerTooth == wc.feedPerTooth);
    CAM_EXPECT(gc.feedPerRev == wc.feedPerRev);
    CAM_EXPECT(gc.maxRadialRatio == wc.maxRadialRatio);
    CAM_EXPECT(gc.maxAxialRatio == wc.maxAxialRatio);
    CAM_EXPECT(gc.coolant == wc.coolant);
  }
  auto flat = lib->get(ToolId{"t-flat-10"});
  CAM_ASSERT(flat.ok());
  CAM_EXPECT(flat->assembly.cutter.fluteLength == 22.0);
  CAM_EXPECT(flat->assembly.gaugeLength == 35.0);  // no holder in the draft file
}

CAM_TEST(ToolLibraryFile, GetUnknownIsNotFound) {
  auto lib = FileToolLibrary::fromTools(fixtureTools());
  CAM_ASSERT(lib.ok());
  auto r = lib->get(ToolId{"t-nope"});
  CAM_ASSERT(!r.ok());
  CAM_EXPECT(r.error().code == ErrorCode::kNotFound);
}

CAM_TEST(ToolLibraryFile, MissingFileIsNotFound) {
  auto r = FileToolLibrary::load("no/such/library.json");
  CAM_ASSERT(!r.ok());
  CAM_EXPECT(r.error().code == ErrorCode::kNotFound);
}

CAM_TEST(ToolLibraryFile, WriteThenParseRoundTrips) {
  const std::string text = writeToolLibrary(fixtureTools());
  auto back = parseToolLibrary(text);
  CAM_ASSERT(back.ok());
  auto sorted = FileToolLibrary::fromTools(fixtureTools());
  CAM_ASSERT(sorted.ok());
  const auto want = sorted->list();
  CAM_ASSERT(back->size() == want.size());
  for (std::size_t i = 0; i < want.size(); ++i) expectSameTool((*back)[i], want[i]);
  // Deterministic: input order does not matter, and rewriting gives the same bytes.
  std::vector<Tool> reversed(want.rbegin(), want.rend());
  CAM_EXPECT(writeToolLibrary(reversed) == text);
  CAM_EXPECT(writeToolLibrary(back.value()) == text);
}

CAM_TEST(ToolLibraryFile, ResolvesHolderReferencesAndDefaults) {
  auto r = parseToolLibrary(R"({
    "schema": "cam.tools/1", "units": "mm",
    "holders": [{"id": "h-er32", "name": "ER32", "profile": [[20, 0], [15, 40]]}],
    "tools": [{"id": "t-bull", "number": 7, "description": "bull",
               "cutter": {"shape": "bull", "diameter": 12, "corner_radius": 1, "flutes": 4},
               "holder": "h-er32", "stick_out": 30,
               "cutting": [{"material": "ISO-P steel", "vc": 180, "fz": 0.06, "coolant": "air"}]}]})");
  CAM_ASSERT(r.ok());
  CAM_ASSERT(r->size() == 1);
  const Tool& t = (*r)[0];
  CAM_EXPECT(t.assembly.holder.name == "ER32");
  CAM_EXPECT(t.assembly.holder.profile.size() == 2);
  CAM_EXPECT(t.assembly.gaugeLength == 70.0);
  CAM_EXPECT(t.lengthOffset == 7);
  CAM_EXPECT(t.diameterOffset == 7);
  CAM_EXPECT(t.assembly.cutter.cornerRadius == 1.0);
  CAM_EXPECT(t.cuttingData[0].coolant == Coolant::kAir);
}

CAM_TEST(ToolLibraryFile, RejectsBadInput) {
  const std::string head = R"({"schema": "cam.tools/1", "units": "mm", "tools": [)";
  const std::string flat = R"("cutter": {"shape": "flat", "diameter": 6, "flutes": 2})";
  expectParseError(head + R"({"id": "a", )" + flat + R"(, "stickout": 3}]})", ErrorCode::kParse,
                   "tools[0].stickout");
  expectParseError(head + R"({"id": "a", "cutter": {"shape": "flat", "diameter": 6, "flute": 2}}]})",
                   ErrorCode::kParse, "tools[0].cutter.flute");
  expectParseError(head + R"({"id": "a", )" + flat + R"(}, {"id": "a", )" + flat + "}]}",
                   ErrorCode::kInvalidArgument, "duplicate tool id a");
  expectParseError(head + R"({"id": "a", "cutter": {"shape": "lollipop", "diameter": 6}}]})",
                   ErrorCode::kParse, "unknown shape");
  expectParseError(head + R"({"id": "a", "cutter": {"shape": "flat", "diameter": 0}}]})",
                   ErrorCode::kInvalidArgument, "diameter");
  expectParseError(head + R"({"id": "a", )" + flat + R"(, "holder": "h-x"}]})",
                   ErrorCode::kInvalidArgument, "no holder");
  expectParseError(head + R"({"id": "a", )" + flat +
                       R"(, "cutting": [{"material": "m", "vc": 100, "coolant": "lava"}]}]})",
                   ErrorCode::kParse, "unknown coolant");
  expectParseError(R"({"schema": "cam.tools/9", "units": "mm", "tools": []})", ErrorCode::kUnsupported,
                   "schema");
  expectParseError(R"({"schema": "cam.tools/1", "units": "in", "tools": []})", ErrorCode::kUnsupported,
                   "units");
  expectParseError(R"({"schema": "cam.tools/1", "units": "mm", "tools": [], "extra": 1})",
                   ErrorCode::kParse, "extra");
}

CAM_TEST(ToolLibraryFile, FromToolsValidates) {
  auto tools = fixtureTools();
  tools.push_back(fixtures::drill6_8());
  auto r = FileToolLibrary::fromTools(tools);
  CAM_ASSERT(!r.ok());
  CAM_EXPECT(r.error().code == ErrorCode::kInvalidArgument);
}

}  // namespace
}  // namespace cam::tools
