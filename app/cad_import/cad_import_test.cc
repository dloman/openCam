// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
// Bundle reading, faces.json matching and face remapping, against temporary bundle folders and
// the fake geometry kernel. The OCCT round trip on fixture bundles is in cad_import_occt_test.cc.
#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <string>
#include <utility>
#include <vector>

#include "app/cad_import/bundle.h"
#include "app/cad_import/face_naming.h"
#include "engine/fakes/fake_geometry_kernel.h"
#include "engine/testing/cam_test.h"

namespace cam::cad_import {
namespace {

namespace fs = std::filesystem;

const char* kManifest = R"({
  "format": "opencam-part/1",
  "source": {"cad": "SolidCraft", "cadVersion": "0.4.1", "document": "doc-7", "part": "body-1", "revision": "r12"},
  "plugin": {"name": "opencam-send", "version": "1.0.0"},
  "units": "mm",
  "faceNames": "step"
})";

// A fresh bundle folder holding the given files; model.step is a placeholder (not loaded here).
fs::path makeBundle(const std::string& name, const std::string& manifest,
                    const std::vector<std::pair<std::string, std::string>>& files = {}, bool withModel = true) {
  const char* tmp = std::getenv("TEST_TMPDIR");
  const fs::path dir = (tmp ? fs::path(tmp) : fs::temp_directory_path()) / ("cad_import_test_" + name);
  fs::remove_all(dir);
  fs::create_directories(dir);
  auto write = [&](const std::string& file, const std::string& text) { std::ofstream(dir / file) << text; };
  write("manifest.json", manifest);
  if (withModel) write("model.step", "ISO-10303-21;\nEND-ISO-10303-21;\n");
  for (const auto& [f, t] : files) write(f, t);
  return dir;
}

std::string replace(std::string s, const std::string& from, const std::string& to) {
  const auto at = s.find(from);
  CAM_EXPECT(at != std::string::npos);
  if (at != std::string::npos) s.replace(at, from.size(), to);
  return s;
}

bool contains(const std::string& s, const std::string& part) { return s.find(part) != std::string::npos; }

}  // namespace

CAM_TEST(ReadBundle, ReadsTheManifest) {
  auto b = readBundle(makeBundle("manifest", kManifest).string());
  CAM_ASSERT(b.ok());
  CAM_EXPECT(b->manifest.source.cad == "SolidCraft");
  CAM_EXPECT(b->manifest.source.cadVersion == "0.4.1");
  CAM_EXPECT(b->manifest.source.document == "doc-7");
  CAM_EXPECT(b->manifest.source.part == "body-1");
  CAM_EXPECT(b->manifest.source.revision == "r12");
  CAM_EXPECT(b->manifest.pluginName == "opencam-send");
  CAM_EXPECT(b->manifest.pluginVersion == "1.0.0");
  CAM_EXPECT(b->manifest.units == "mm");
  CAM_EXPECT(b->manifest.faceNames == FaceNameSource::kStep);
  CAM_EXPECT(fs::path(b->modelPath).filename() == "model.step");
  CAM_EXPECT(b->faces.empty());
  CAM_EXPECT(b->warnings.empty());
}

CAM_TEST(ReadBundle, ReadsFacesAndParameters) {
  const std::string manifest = replace(kManifest, R"("faceNames": "step")", R"("faceNames": "faces")");
  auto b = readBundle(makeBundle("faces", manifest,
                                 {{"faces.json", R"({"faces": [
                                     {"id": "F1", "point": [1, 2, 3], "normal": [0, 0, 1], "surface": "plane"},
                                     {"id": "F2", "point": [4, 5, 6], "normal": [0.6, 0.8, 0]}]})"},
                                  {"params.json", R"({"parameters": [
                                     {"name": "width", "value": 12.5, "unit": "mm"},
                                     {"name": "count", "value": 3},
                                     {"name": "material", "value": "6061"}]})"}})
                          .string());
  CAM_ASSERT(b.ok());
  CAM_ASSERT(b->faces.size() == 2);
  CAM_EXPECT(b->faces[0].id == "F1" && b->faces[0].point == (Vec3{1, 2, 3}) && b->faces[0].surface == "plane");
  CAM_EXPECT(b->faces[1].normal == (Vec3{0.6, 0.8, 0}) && b->faces[1].surface.empty());
  CAM_ASSERT(b->parameters.size() == 3);
  CAM_EXPECT(b->parameters[0].value == "12.5" && b->parameters[0].unit == "mm");
  CAM_EXPECT(b->parameters[1].value == "3" && b->parameters[1].unit.empty());
  CAM_EXPECT(b->parameters[2].value == "6061");
}

CAM_TEST(ReadBundle, UnknownKeysAndUnusedFacesAreWarnings) {
  const std::string manifest = replace(kManifest, R"("units": "mm",)", R"("units": "mm", "color": "red",)");
  auto b = readBundle(makeBundle("unknown", manifest, {{"faces.json", R"({"faces": []})"}}).string());
  CAM_ASSERT(b.ok());
  CAM_ASSERT(b->warnings.size() == 2);
  CAM_EXPECT(b->warnings[0] == "manifest.json: unknown key color ignored");
  CAM_EXPECT(contains(b->warnings[1], "faces.json ignored"));
}

CAM_TEST(ReadBundle, MissingFilesAreNotFound) {
  auto none = readBundle("/nonexistent/opencam/bundle");
  CAM_ASSERT(!none.ok());
  CAM_EXPECT(none.error().code == ErrorCode::kNotFound);

  auto noModel = readBundle(makeBundle("nomodel", kManifest, {}, /*withModel=*/false).string());
  CAM_ASSERT(!noModel.ok());
  CAM_EXPECT(noModel.error().code == ErrorCode::kNotFound && contains(noModel.error().message, "model.step"));

  const fs::path dir = makeBundle("nomanifest", kManifest);
  fs::remove(dir / "manifest.json");
  auto noManifest = readBundle(dir.string());
  CAM_ASSERT(!noManifest.ok());
  CAM_EXPECT(noManifest.error().code == ErrorCode::kNotFound);

  const std::string faces = replace(kManifest, R"("faceNames": "step")", R"("faceNames": "faces")");
  auto noFaces = readBundle(makeBundle("nofaces", faces).string());
  CAM_ASSERT(!noFaces.ok());
  CAM_EXPECT(noFaces.error().code == ErrorCode::kNotFound && contains(noFaces.error().message, "faces.json"));
}

CAM_TEST(ReadBundle, OtherFormatVersionsAreUnsupported) {
  auto b = readBundle(makeBundle("v2", replace(kManifest, "opencam-part/1", "opencam-part/2")).string());
  CAM_ASSERT(!b.ok());
  CAM_EXPECT(b.error().code == ErrorCode::kUnsupported);
  CAM_EXPECT(contains(b.error().message, "opencam-part/2"));
}

CAM_TEST(ReadBundle, ReportsEveryProblemAtOnce) {
  std::string m = replace(kManifest, R"("units": "mm")", R"("units": "furlong")");
  m = replace(m, R"("document": "doc-7", )", "");
  m = replace(m, R"("faceNames": "step")", R"("faceNames": "auto")");
  auto b = readBundle(makeBundle("many", m).string());
  CAM_ASSERT(!b.ok());
  CAM_EXPECT(b.error().code == ErrorCode::kParse);  // the missing field is a parse problem
  const std::string& msg = b.error().message;
  CAM_EXPECT(contains(msg, "manifest.json.source.document: missing"));
  CAM_EXPECT(contains(msg, "manifest.json.units: \"furlong\""));
  CAM_EXPECT(contains(msg, "manifest.json.faceNames: \"auto\""));
}

CAM_TEST(ReadBundle, RejectsBadFaceEntries) {
  const std::string m = replace(kManifest, R"("faceNames": "step")", R"("faceNames": "faces")");
  auto b = readBundle(makeBundle("badfaces", m, {{"faces.json", R"({"faces": [
      {"id": "A", "point": [0, 0, 0], "normal": [0, 0, 2]},
      {"id": "A", "point": [0, 0], "normal": [0, 0, 1]},
      {"id": "B", "point": [0, 0, 0], "normal": [1, 0, 0], "surface": "nurbs"}]})"}})
                          .string());
  CAM_ASSERT(!b.ok());
  const std::string& msg = b.error().message;
  CAM_EXPECT(contains(msg, "faces[0].normal: not a unit vector"));
  CAM_EXPECT(contains(msg, "faces[1].point: expected [x, y, z]"));
  CAM_EXPECT(contains(msg, "faces[1].id: \"A\" appears more than once"));
  CAM_EXPECT(contains(msg, "faces[2].surface: \"nurbs\""));
}

CAM_TEST(ReadBundle, SameSourceIgnoresRevisionAndVersions) {
  Manifest a, b;
  a.source = {"SolidCraft", "0.4.1", "doc-7", "body-1", "r12"};
  b.source = {"SolidCraft", "0.5.0", "doc-7", "body-1", "r13"};
  b.pluginVersion = "2.0";
  CAM_EXPECT(sameSource(a, b));
  b.source.part = "body-2";
  CAM_EXPECT(!sameSource(a, b));
}

// faces.json matching against the fake kernel's box: 100 x 60 x 20, six named planar faces.
namespace {

struct FakeBox {
  fakes::FakeGeometryKernel kernel;
  std::vector<FaceInfo> faces;
  Mesh mesh;
  FakeBox() {
    auto h = kernel.load("fake://box", ImportOptions{});
    CAM_ASSERT(h.ok());
    faces = kernel.faces(h.value()).value();
    mesh = kernel.tessellate(h.value(), TessellationOptions{}).value();
  }
  std::string nameOf(const std::vector<NamedFace>& named, const std::string& modelName) const {
    for (std::size_t i = 0; i < faces.size(); ++i)
      if (faces[i].name == modelName) return named[i].name;
    return "?";
  }
};

FaceEntry entry(std::string id, Vec3 p, Vec3 n, std::string surface = "") { return {std::move(id), p, n, std::move(surface)}; }

}  // namespace

CAM_TEST(NameFacesFromPoints, NamesEveryFaceOfTheBox) {
  FakeBox box;
  const std::vector<FaceEntry> entries = {
      entry("T", {10, 10, 20}, {0, 0, 1}, "plane"), entry("B", {50, 30, 0}, {0, 0, -1}),
      entry("X0", {0, 30, 10}, {-1, 0, 0}),          entry("X1", {100, 30, 10}, {1, 0, 0}),
      entry("Y0", {50, 0, 10}, {0, -1, 0}),          entry("Y1", {50, 60, 10}, {0, 1, 0})};
  std::vector<std::string> warnings;
  auto r = nameFacesFromPoints(box.faces, box.mesh, entries, MatchTolerances{}, &warnings);
  CAM_ASSERT(r.ok());
  CAM_ASSERT(r->size() == box.faces.size());
  for (std::size_t i = 0; i < r->size(); ++i) CAM_EXPECT((*r)[i].id == box.faces[i].id);
  CAM_EXPECT(box.nameOf(*r, "top") == "T");
  CAM_EXPECT(box.nameOf(*r, "bottom") == "B");
  CAM_EXPECT(box.nameOf(*r, "side_xmin") == "X0");
  CAM_EXPECT(box.nameOf(*r, "side_xmax") == "X1");
  CAM_EXPECT(box.nameOf(*r, "side_ymin") == "Y0");
  CAM_EXPECT(box.nameOf(*r, "side_ymax") == "Y1");
  CAM_EXPECT(warnings.empty());
}

CAM_TEST(NameFacesFromPoints, FacesWithoutEntriesStayUnnamed) {
  FakeBox box;
  auto r = nameFacesFromPoints(box.faces, box.mesh, {entry("T", {10, 10, 20}, {0, 0, 1})}, MatchTolerances{});
  CAM_ASSERT(r.ok());
  int named = 0;
  for (const auto& f : *r) named += f.name.empty() ? 0 : 1;
  CAM_EXPECT(named == 1);
}

CAM_TEST(NameFacesFromPoints, NormalSeparatesFacesAtAnEdge) {
  FakeBox box;
  // On the edge between side_xmin and bottom: the normal picks the face.
  auto r = nameFacesFromPoints(box.faces, box.mesh, {entry("E", {0, 30, 0}, {-1, 0, 0})}, MatchTolerances{});
  CAM_ASSERT(r.ok());
  CAM_EXPECT(box.nameOf(*r, "side_xmin") == "E");
}

CAM_TEST(NameFacesFromPoints, RefusesToGuess) {
  FakeBox box;
  const double s = std::sqrt(0.5);
  auto r = nameFacesFromPoints(box.faces, box.mesh,
                               {entry("Off", {50, 30, 0.5}, {0, 0, -1}),   // 0.5 mm off the bottom
                                entry("Tilted", {0, 30, 0}, {-s, 0, -s}),  // normal fits neither face
                                entry("T1", {10, 10, 20}, {0, 0, 1}),
                                entry("T2", {90, 50, 20}, {0, 0, 1})},     // second entry on the top
                               MatchTolerances{});
  CAM_ASSERT(!r.ok());
  CAM_EXPECT(r.error().code == ErrorCode::kInvalidArgument);
  const std::string& msg = r.error().message;
  CAM_EXPECT(contains(msg, "\"Off\" matches no face"));
  CAM_EXPECT(contains(msg, "\"Tilted\" matches no face"));
  CAM_EXPECT(contains(msg, "\"T1\" and \"T2\" both match face"));
}

CAM_TEST(NameFacesFromPoints, PointOnTwoCoplanarFacesIsAmbiguous) {
  // Two faces split one plane along x = 1; a point on the seam touches both.
  Mesh m;
  m.vertices = {{0, 0, 0}, {1, 0, 0}, {1, 1, 0}, {0, 1, 0}, {2, 0, 0}, {2, 1, 0}};
  m.indices = {0, 1, 2, 0, 2, 3, 1, 4, 5, 1, 5, 2};
  m.faceIds = {FaceId{1}, FaceId{1}, FaceId{2}, FaceId{2}};
  std::vector<FaceInfo> faces(2);
  faces[0].id = FaceId{1};
  faces[1].id = FaceId{2};
  auto r = nameFacesFromPoints(faces, m, {entry("S", {1, 0.5, 0}, {0, 0, 1})}, MatchTolerances{});
  CAM_ASSERT(!r.ok());
  CAM_EXPECT(contains(r.error().message, "\"S\" matches several faces (1, 2)"));
}

CAM_TEST(NameFacesFromPoints, SurfaceDisagreementIsAWarning) {
  FakeBox box;
  std::vector<std::string> warnings;
  auto r = nameFacesFromPoints(box.faces, box.mesh, {entry("T", {10, 10, 20}, {0, 0, 1}, "bspline")},
                               MatchTolerances{}, &warnings);
  CAM_ASSERT(r.ok());
  CAM_ASSERT(warnings.size() == 1);
  CAM_EXPECT(contains(warnings[0], "says bspline, the model has plane"));
}

CAM_TEST(NameFacesFromPoints, NeedsFaceIds) {
  FakeBox box;
  Mesh m = box.mesh;
  m.faceIds.clear();
  auto r = nameFacesFromPoints(box.faces, m, {}, MatchTolerances{});
  CAM_ASSERT(!r.ok());
  CAM_EXPECT(r.error().code == ErrorCode::kInvalidArgument);
}

CAM_TEST(RemapFaces, MovesOnlyNamesUniqueInBothModels) {
  const std::vector<NamedFace> oldFaces = {{FaceId{1}, "top"},  {FaceId{2}, "bottom"}, {FaceId{3}, "hole"},
                                           {FaceId{4}, "hole"}, {FaceId{5}, "slot"},   {FaceId{6}, ""},
                                           {FaceId{7}, "rib"}};
  const std::vector<NamedFace> newFaces = {{FaceId{10}, "bottom"}, {FaceId{11}, "top"}, {FaceId{12}, "hole"},
                                           {FaceId{13}, "rib"},    {FaceId{14}, "rib"}, {FaceId{15}, "boss"},
                                           {FaceId{16}, ""}};
  const FaceRemap r = remapFaces(oldFaces, newFaces);
  CAM_ASSERT(r.moved.size() == 2);
  CAM_EXPECT(r.moved[0].name == "bottom" && r.moved[0].oldId == FaceId{2} && r.moved[0].newId == FaceId{10});
  CAM_EXPECT(r.moved[1].name == "top" && r.moved[1].oldId == FaceId{1} && r.moved[1].newId == FaceId{11});
  CAM_EXPECT(r.lost == std::vector<std::string>{"slot"});
  CAM_EXPECT((r.ambiguous == std::vector<std::string>{"hole", "rib"}));  // twice in old; twice in new
  CAM_EXPECT(r.added == std::vector<std::string>{"boss"});
  CAM_EXPECT(r.unnamed == std::vector<FaceId>{FaceId{6}});
  CAM_EXPECT(newFaceFor(r, FaceId{1}) == FaceId{11});
  for (std::uint64_t id : {3, 4, 5, 6, 7}) CAM_EXPECT(!newFaceFor(r, FaceId{id}).has_value());
}

CAM_TEST(RemapFaces, NamesAreExact) {
  const FaceRemap r = remapFaces({{FaceId{1}, "Top"}}, {{FaceId{2}, "top"}, {FaceId{3}, "Top "}});
  CAM_EXPECT(r.moved.empty());
  CAM_EXPECT(r.lost == std::vector<std::string>{"Top"});
  CAM_EXPECT((r.added == std::vector<std::string>{"Top ", "top"}));
}

CAM_TEST(RemapFaces, IsDeterministicWhateverTheInputOrder) {
  std::vector<NamedFace> a = {{FaceId{1}, "c"}, {FaceId{2}, "a"}, {FaceId{3}, "b"}};
  std::vector<NamedFace> b = {{FaceId{9}, "b"}, {FaceId{8}, "a"}, {FaceId{7}, "c"}};
  const FaceRemap r1 = remapFaces(a, b);
  std::reverse(a.begin(), a.end());
  std::reverse(b.begin(), b.end());
  const FaceRemap r2 = remapFaces(a, b);
  CAM_ASSERT(r1.moved.size() == 3 && r2.moved.size() == 3);
  for (int i = 0; i < 3; ++i) {
    CAM_EXPECT(r1.moved[i].name == r2.moved[i].name);
    CAM_EXPECT(r1.moved[i].newId == r2.moved[i].newId);
  }
}

}  // namespace cam::cad_import
