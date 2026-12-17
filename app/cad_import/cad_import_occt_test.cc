// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
// Fixture bundles (fixtures/bundles) imported through the OCCT geometry kernel: STEP names,
// faces.json matching, and remapping from revision 1 (box) to revision 2 (pocket added).
#include <filesystem>
#include <set>
#include <string>
#include <vector>

#include "app/cad_import/import.h"
#include "engine/adapters/occt/occt_geometry_kernel.h"
#include "engine/testing/cam_test.h"
#include "engine/testing/data_file.h"

namespace cam::cad_import {
namespace {

std::string bundle(const std::string& name) {
  return std::filesystem::path(testing::dataFilePath("fixtures/bundles/" + name + "/manifest.json"))
      .parent_path()
      .string();
}

std::multiset<std::string> names(const std::vector<NamedFace>& faces) {
  std::multiset<std::string> out;
  for (const auto& f : faces) out.insert(f.name);
  return out;
}

}  // namespace

CAM_TEST(CadImportOcct, BundleModelsMatchTheStepFixtures) {
  for (auto [b, step] : {std::pair{"box_v1", "box"}, {"pocket_block_v2", "pocket_block"},
                         {"pocket_block_faces", "pocket_block"}}) {
    const std::string copy = testing::readDataFile(std::string("fixtures/bundles/") + b + "/model.step");
    CAM_EXPECT(!copy.empty());
    CAM_EXPECT(copy == testing::readDataFile(std::string("fixtures/step/") + step + ".step"));
  }
}

CAM_TEST(CadImportOcct, StepNames) {
  adapters::OcctGeometryKernel kernel;
  auto part = importBundle(kernel, bundle("box_v1"));
  CAM_ASSERT(part.ok());
  CAM_EXPECT(part->bundle.manifest.source.document == "fixture-block");
  CAM_EXPECT((names(part->faces) ==
              std::multiset<std::string>{"bottom", "side_xmax", "side_xmin", "side_ymax", "side_ymin", "top"}));
  CAM_EXPECT(part->warnings.empty());
  const auto faces = kernel.faces(part->model).value();
  CAM_ASSERT(faces.size() == part->faces.size());
  for (std::size_t i = 0; i < faces.size(); ++i) CAM_EXPECT(faces[i].id == part->faces[i].id);
}

CAM_TEST(CadImportOcct, RepeatedStepNamesAreWarned) {
  adapters::OcctGeometryKernel kernel;
  auto part = importBundle(kernel, bundle("pocket_block_v2"));
  CAM_ASSERT(part.ok());
  CAM_ASSERT(part->warnings.size() == 1);
  CAM_EXPECT(part->warnings[0] == "face name \"pocket_wall\" is on several faces");
}

CAM_TEST(CadImportOcct, FacesJsonPointsNameTheRightFaces) {
  adapters::OcctGeometryKernel kernel;
  auto part = importBundle(kernel, bundle("pocket_block_faces"));
  CAM_ASSERT(part.ok());
  CAM_EXPECT(part->warnings.empty());
  CAM_ASSERT(part->bundle.parameters.size() == 2);
  CAM_EXPECT(part->bundle.parameters[0].name == "PocketDepth" && part->bundle.parameters[0].value == "8");
  // The STEP file also carries names (the fixture generator's); they say which face each
  // faces.json entry must land on. The bundle's faceNames "faces" means only faces.json is used.
  const auto faces = kernel.faces(part->model).value();
  CAM_ASSERT(faces.size() == 15 && part->faces.size() == 15);
  const std::vector<std::pair<std::string, std::string>> expected = {
      {"Face1", "bottom"},    {"Face2", "top"},       {"Face3", "side_xmin"},
      {"Face4", "side_xmax"}, {"Face5", "side_ymin"}, {"Face6", "side_ymax"},
      {"Face7", "pocket_floor"}, {"Face8", "pocket_wall"}, {"Face9", "pocket_wall"}};
  int named = 0;
  for (std::size_t i = 0; i < faces.size(); ++i) {
    if (part->faces[i].name.empty()) continue;
    ++named;
    bool found = false;
    for (const auto& [id, stepName] : expected)
      if (part->faces[i].name == id) {
        found = true;
        CAM_EXPECT(faces[i].name == stepName);
      }
    CAM_EXPECT(found);
  }
  CAM_EXPECT(named == 9);
  // Face8 is the flat wall at y = 20, Face9 the corner cylinder at (35, 25).
  for (std::size_t i = 0; i < faces.size(); ++i) {
    if (part->faces[i].name == "Face8") {
      CAM_EXPECT(faces[i].type == SurfaceType::kPlane);
      CAM_EXPECT_NEAR(faces[i].bounds.min.y, 20.0, 1e-6);
      CAM_EXPECT_NEAR(faces[i].bounds.max.y, 20.0, 1e-6);
    }
    if (part->faces[i].name == "Face9") {
      CAM_EXPECT(faces[i].type == SurfaceType::kCylinder);
      CAM_EXPECT_NEAR(faces[i].radius, 5.0, 1e-6);
      CAM_EXPECT_NEAR(faces[i].bounds.min.x, 30.0, 1e-6);
      CAM_EXPECT_NEAR(faces[i].bounds.min.y, 20.0, 1e-6);
    }
  }
}

CAM_TEST(CadImportOcct, ReSendMovesFacesByName) {
  adapters::OcctGeometryKernel kernel;
  auto v1 = importBundle(kernel, bundle("box_v1"));
  auto v2 = importBundle(kernel, bundle("pocket_block_v2"));
  CAM_ASSERT(v1.ok() && v2.ok());
  CAM_ASSERT(sameSource(v1->bundle.manifest, v2->bundle.manifest));

  const FaceRemap forward = remapFaces(v1->faces, v2->faces);
  CAM_EXPECT(forward.moved.size() == 6);
  CAM_EXPECT(forward.lost.empty() && forward.ambiguous.empty() && forward.unnamed.empty());
  CAM_EXPECT((forward.added == std::vector<std::string>{"pocket_floor", "pocket_wall"}));
  // Each moved face keeps its geometry role: same name in the new model's own face list.
  const auto newFaces = kernel.faces(v2->model).value();
  for (const auto& m : forward.moved)
    for (const auto& f : newFaces)
      if (f.id == m.newId) CAM_EXPECT(f.name == m.name);

  // Going back (pocket removed): the pocket faces are lost, never moved somewhere else.
  const FaceRemap back = remapFaces(v2->faces, v1->faces);
  CAM_EXPECT(back.moved.size() == 6);
  CAM_EXPECT((back.lost == std::vector<std::string>{"pocket_floor", "pocket_wall"}));
  for (const auto& f : v2->faces)
    if (f.name == "pocket_floor" || f.name == "pocket_wall") CAM_EXPECT(!newFaceFor(back, f.id).has_value());
}

}  // namespace cam::cad_import
