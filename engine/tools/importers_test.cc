// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
#include "engine/tools/importers.h"

#include <string>
#include <vector>

#include "engine/testing/cam_test.h"
#include "engine/testing/data_file.h"
#include "engine/types/units.h"

namespace cam::tools {
namespace {

void expectLines(const std::vector<std::string>& got, const std::vector<std::string>& want) {
  bool same = got == want;
  CAM_EXPECT(same);
  if (!same) {
    std::string msg = "got:\n";
    for (const auto& s : got) msg += "  " + s + "\n";
    msg += "want:\n";
    for (const auto& s : want) msg += "  " + s + "\n";
    ::cam::testing::reportFailure(__FILE__, __LINE__, msg);
  }
}

const Tool* byId(const ImportedTools& imported, const std::string& id) {
  for (const auto& t : imported.tools)
    if (t.id.value == id) return &t;
  return nullptr;
}

CAM_TEST(FusionImporter, MapsToolsAndReportsEveryUnmappedField) {
  FusionJsonImporter imp;
  CAM_EXPECT(imp.format() == "fusion-json");
  auto r = imp.importFile(::cam::testing::dataFilePath("engine/tools/testdata/fusion_library.json"));
  CAM_ASSERT(r.ok());
  CAM_ASSERT(r->tools.size() == 3);

  const Tool* flat = byId(*r, "f-flat-10");
  CAM_ASSERT(flat);
  const Cutter& c = flat->assembly.cutter;
  CAM_EXPECT(c.shape == CutterShape::kFlat);
  CAM_EXPECT(c.diameter == 10.0);
  CAM_EXPECT(c.fluteLength == 22.0);
  CAM_EXPECT(c.shoulderLength == 30.0);
  CAM_EXPECT(c.overallLength == 75.0);
  CAM_EXPECT(c.flutes == 3);
  CAM_EXPECT(flat->number == 1);
  CAM_EXPECT(flat->lengthOffset == 11);
  CAM_EXPECT(flat->diameterOffset == 21);
  CAM_EXPECT(flat->assembly.stickOut == 35.0);
  // Holder: segments from the nose upward become a profile from the gauge line down.
  CAM_EXPECT(flat->assembly.holder.name == "ER32 test holder");
  const auto& prof = flat->assembly.holder.profile;
  CAM_ASSERT(prof.size() == 3);
  CAM_EXPECT(prof[0].x == 31.75 && prof[0].y == 0.0);
  CAM_EXPECT(prof[1].x == 25.0 && prof[1].y == 30.0);
  CAM_EXPECT(prof[2].x == 20.0 && prof[2].y == 60.0);
  CAM_EXPECT(flat->assembly.gaugeLength == 95.0);
  CAM_ASSERT(flat->cuttingData.size() == 1);
  CAM_EXPECT(flat->cuttingData[0].materialGroup == "ISO-N aluminum");
  CAM_EXPECT(flat->cuttingData[0].surfaceSpeed == 300.0);
  CAM_EXPECT(flat->cuttingData[0].feedPerTooth == 0.05);
  CAM_EXPECT(flat->cuttingData[0].maxRadialRatio == 0.5);
  CAM_EXPECT(flat->cuttingData[0].maxAxialRatio == 1.0);
  CAM_EXPECT(flat->cuttingData[0].coolant == Coolant::kFlood);

  // Inch tool: lengths x25.4, v_c ft/min -> m/min, f_z in -> mm.
  const Tool* ball = byId(*r, "f-ball-quarter");
  CAM_ASSERT(ball);
  CAM_EXPECT(ball->assembly.cutter.shape == CutterShape::kBall);
  CAM_EXPECT_NEAR(ball->assembly.cutter.diameter, 6.35, 1e-12);
  CAM_EXPECT_NEAR(ball->assembly.cutter.cornerRadius, 3.175, 1e-12);
  CAM_EXPECT_NEAR(ball->assembly.stickOut, 31.75, 1e-12);
  CAM_ASSERT(ball->cuttingData.size() == 1);
  CAM_EXPECT_NEAR(ball->cuttingData[0].surfaceSpeed, 121.92, 1e-9);
  CAM_EXPECT_NEAR(ball->cuttingData[0].feedPerTooth, 0.0254, 1e-12);
  CAM_EXPECT(ball->cuttingData[0].maxRadialRatio == 0.0);  // use-stepover false
  CAM_EXPECT(ball->cuttingData[0].coolant == Coolant::kMist);
  CAM_EXPECT(ball->lengthOffset == 2);

  const Tool* tap = byId(*r, "f-tap-m6-lh");
  CAM_ASSERT(tap);
  CAM_EXPECT(tap->assembly.cutter.shape == CutterShape::kTap);
  CAM_EXPECT(tap->assembly.cutter.threadPitch == 1.0);

  expectLines(r->unmappedFields, {
      "data[0].BMC",
      "data[0].vendor",
      "data[0].geometry.CSP",
      "data[0].holder.guid",
      "data[0].post-process.comment",
      "data[0].start-values.presets[0].n",
      "data[0].start-values.presets[0].v_f",
      "data[1].geometry.TA",
      "data[1].start-values.presets[0].stepover",
      "data[2].type: left-hand tap imported as right-hand",
      "data[2].geometry.HAND: left-hand cutters are not representable",
      "data[3].type: unsupported type \"holder\", entry skipped",
      "data[4].type: unsupported type \"form mill\", entry skipped",
      "library-name",
  });
}

CAM_TEST(FusionImporter, RejectsNonLibraries) {
  FusionJsonImporter imp;
  auto r = imp.importText(R"({"tools": []})", "x.json");
  CAM_ASSERT(!r.ok());
  CAM_EXPECT(r.error().code == ErrorCode::kParse);
  auto bad = imp.importText("{", "x.json");
  CAM_ASSERT(!bad.ok());
  CAM_EXPECT(bad.error().code == ErrorCode::kParse);
  auto missing = imp.importFile("no/such/file.json");
  CAM_ASSERT(!missing.ok());
  CAM_EXPECT(missing.error().code == ErrorCode::kNotFound);
}

CAM_TEST(FusionImporter, WrongValueKindsAreReported) {
  FusionJsonImporter imp;
  auto r = imp.importText(R"({"data": [{"type": "drill", "guid": "d", "unit": "millimeters",
      "geometry": {"DC": 5, "SIG": "118", "NOF": 2.5}}]})", "x.json");
  CAM_ASSERT(r.ok());
  CAM_ASSERT(r->tools.size() == 1);
  CAM_EXPECT(r->tools[0].assembly.cutter.tipAngle == 0.0);
  expectLines(r->unmappedFields, {
      "data[0].geometry.NOF: expected an integer",
      "data[0].geometry.SIG: expected a number, got \"118\"",
  });
}

CAM_TEST(FreeCadImporter, ImportsLibraryAndReportsEveryUnmappedField) {
  FreeCadToolBitImporter imp;
  CAM_EXPECT(imp.format() == "freecad-toolbit");
  auto r = imp.importFile(
      ::cam::testing::dataFilePath("engine/tools/testdata/freecad/Library/Default.fctl"));
  CAM_ASSERT(r.ok());
  CAM_ASSERT(r->tools.size() == 2);

  const Tool* em = byId(*r, "6mm_Endmill");
  CAM_ASSERT(em);
  CAM_EXPECT(em->number == 1);
  CAM_EXPECT(em->lengthOffset == 1);
  CAM_EXPECT(em->description == "6mm Endmill");
  CAM_EXPECT(em->assembly.cutter.shape == CutterShape::kFlat);
  CAM_EXPECT(em->assembly.cutter.diameter == 6.0);
  CAM_EXPECT(em->assembly.cutter.fluteLength == 20.0);
  CAM_EXPECT(em->assembly.cutter.overallLength == 50.0);
  CAM_EXPECT(em->assembly.cutter.shankDiameter == 6.0);
  CAM_EXPECT(em->assembly.cutter.flutes == 2);

  const Tool* ch = byId(*r, "90deg_Chamfer");
  CAM_ASSERT(ch);
  CAM_EXPECT(ch->number == 2);
  CAM_EXPECT(ch->assembly.cutter.shape == CutterShape::kChamfer);
  CAM_EXPECT_NEAR(ch->assembly.cutter.diameter, 12.7, 1e-12);
  CAM_EXPECT_NEAR(ch->assembly.cutter.tipAngle, kPi / 2.0, 1e-12);
  CAM_EXPECT(ch->assembly.cutter.tipDiameter == 1.0);

  expectLines(r->unmappedFields, {
      "6mm_Endmill.fctb: parameter.Material",
      "6mm_Endmill.fctb: attribute.Chipload",
      "Slitting_Saw.fctb: shape: unsupported shape \"slittingsaw.fcstd\", bit skipped",
      "Default.fctl: tools[3].path: bit file \"Missing.fctb\" not found, entry skipped",
  });
}

CAM_TEST(FreeCadImporter, ImportsSingleBit) {
  FreeCadToolBitImporter imp;
  auto r = imp.importFile(
      ::cam::testing::dataFilePath("engine/tools/testdata/freecad/Bit/6mm_Endmill.fctb"));
  CAM_ASSERT(r.ok());
  CAM_ASSERT(r->tools.size() == 1);
  CAM_EXPECT(r->tools[0].number == 0);
  CAM_EXPECT(r->unmappedFields.size() == 2);
}

CAM_TEST(FreeCadImporter, RejectsOtherExtensions) {
  FreeCadToolBitImporter imp;
  auto r = imp.importFile("tools.json");
  CAM_ASSERT(!r.ok());
  CAM_EXPECT(r.error().code == ErrorCode::kUnsupported);
}

}  // namespace
}  // namespace cam::tools
