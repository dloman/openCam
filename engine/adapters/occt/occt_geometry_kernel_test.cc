// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
// Tests for the OCCT GeometryKernel adapter: the port conformance suite on STEP exports of the
// three fake parts, plus what the suite does not cover (true arcs and loop orientation in
// sections, tilted frames, the half-open section convention, tessellation, IGES, errors,
// concurrent queries).
#include <IFSelect_ReturnStatus.hxx>
#include <IGESControl_Controller.hxx>
#include <IGESControl_Writer.hxx>
#include <Interface_Static.hxx>
#include <STEPControl_Reader.hxx>

#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <memory>
#include <set>
#include <string>
#include <thread>
#include <vector>

#include "engine/adapters/occt/occt_geometry_kernel.h"
#include "engine/conformance/geometry_kernel_conformance.h"
#include "engine/testing/cam_test.h"
#include "engine/testing/data_file.h"
#include "engine/types/units.h"

using namespace cam;
using adapters::OcctGeometryKernel;

namespace {

std::string stepPath(const std::string& name) {
  return testing::dataFilePath("fixtures/step/" + name + ".step");
}

std::filesystem::path tempPath(const std::string& name) {
  const char* dir = std::getenv("TEST_TMPDIR");
  return (dir ? std::filesystem::path(dir) : std::filesystem::temp_directory_path()) / name;
}

struct Loaded {
  std::unique_ptr<OcctGeometryKernel> kernel = std::make_unique<OcctGeometryKernel>();
  ModelHandle handle;
};

Loaded load(const std::string& name) {
  Loaded l;
  auto h = l.kernel->load(stepPath(name), ImportOptions{});
  if (h.ok()) l.handle = h.value();
  else testing::reportFailure(__FILE__, __LINE__, "cannot load " + name + ": " + h.error().message);
  return l;
}

int arcCount(const Loop2D& loop) {
  int n = 0;
  for (const auto& s : loop.segs) n += std::holds_alternative<ArcSeg2>(s) ? 1 : 0;
  return n;
}

const double kHoleArea = kPi * 4.0 * 4.0;

}  // namespace

CAM_TEST(OcctKernel, CapabilitiesAreAllOn) {
  const KernelCapabilities c = OcctGeometryKernel().capabilities();
  CAM_EXPECT(c.importStep && c.importIges && c.tessellate && c.section && c.faces);
}

CAM_TEST(OcctKernel, PlateSectionHasTrueArcsAndOrientedLoops) {
  Loaded p = load("plate_with_holes");
  auto r = p.kernel->section(p.handle, Frame::identity(), 5.0);
  CAM_ASSERT(r.ok());
  CAM_ASSERT(r.value().loops.size() == 5);
  int outer = 0, holes = 0;
  for (const auto& l : r.value().loops) {
    if (isCounterClockwise(l)) {
      ++outer;
      CAM_EXPECT(arcCount(l) == 0);
      CAM_EXPECT_NEAR(signedArea(l), 6000.0, 1e-9);
    } else {
      ++holes;
      CAM_EXPECT(arcCount(l) == static_cast<int>(l.segs.size()));  // only arcs, no polyline
      for (const auto& s : l.segs) CAM_EXPECT_NEAR(radius(std::get<ArcSeg2>(s)), 4.0, 1e-9);
      CAM_EXPECT_NEAR(signedArea(l), -kHoleArea, 1e-9);
    }
  }
  CAM_EXPECT(outer == 1 && holes == 4);
  CAM_EXPECT(isCounterClockwise(r.value().loops.front()));  // each outer loop precedes its holes
}

CAM_TEST(OcctKernel, PocketSectionHasRoundedCorners) {
  Loaded p = load("pocket_block");
  auto r = p.kernel->section(p.handle, Frame::identity(), 15.0);
  CAM_ASSERT(r.ok());
  CAM_ASSERT(r.value().loops.size() == 2);
  const Loop2D& hole = r.value().loops[1];
  CAM_EXPECT(!isCounterClockwise(hole));
  CAM_EXPECT(arcCount(hole) == 4);
  CAM_EXPECT(hole.segs.size() == 8);
}

CAM_TEST(OcctKernel, SectionOnHorizontalFaceSeesMaterialAbove) {
  Loaded b = load("box");
  auto top = b.kernel->section(b.handle, Frame::identity(), 20.0);
  auto bottom = b.kernel->section(b.handle, Frame::identity(), 0.0);
  CAM_ASSERT(top.ok() && bottom.ok());
  CAM_EXPECT(top.value().empty());
  CAM_EXPECT_NEAR(area(bottom.value()), 6000.0, 1e-9);

  Loaded p = load("pocket_block");
  auto floor = p.kernel->section(p.handle, Frame::identity(), 12.0);  // the pocket floor
  CAM_ASSERT(floor.ok());
  CAM_EXPECT(floor.value().loops.size() == 2);
}

CAM_TEST(OcctKernel, SectionInRotatedFrame) {
  // Frame looking along +Y: local x = model X, local y = model Z, local z = model -Y.
  Frame f;
  f.x = {1, 0, 0};
  f.y = {0, 0, 1};
  f.z = {0, -1, 0};
  CAM_ASSERT(f.isValid());

  Loaded b = load("box");
  auto r = b.kernel->section(b.handle, f, -30.0);  // model plane y = 30
  CAM_ASSERT(r.ok());
  CAM_ASSERT(r.value().loops.size() == 1);
  CAM_EXPECT_NEAR(area(r.value()), 100.0 * 20.0, 1e-9);
  const Box2 bb = bounds(r.value());
  CAM_EXPECT(nearlyEqual(bb.min, Vec2{0, 0}, 1e-9) && nearlyEqual(bb.max, Vec2{100, 20}, 1e-9));

  // Through the axes of the two holes at y = 15: three separate strips of material.
  Loaded p = load("plate_with_holes");
  auto s = p.kernel->section(p.handle, f, -15.0);
  CAM_ASSERT(s.ok());
  CAM_EXPECT(s.value().loops.size() == 3);
  CAM_EXPECT_NEAR(area(s.value()), 10.0 * (11.0 + 62.0 + 11.0), 1e-9);
  for (const auto& l : s.value().loops) CAM_EXPECT(isCounterClockwise(l) && isClosed(l, 1e-9));
}

CAM_TEST(OcctKernel, TiltedSectionThroughHolesIsClosedAndPlausible) {
  // Plane tilted 30 degrees about X through the axes of the holes at y = 15. It spans the
  // plate's thickness over local y in [-10, 10] and cuts both holes as ellipses (polylines).
  const double a = 30.0 * kPi / 180.0;
  Frame f;
  f.origin = {0, 15, 5};
  f.x = {1, 0, 0};
  f.y = {0, std::cos(a), std::sin(a)};
  f.z = {0, -std::sin(a), std::cos(a)};
  CAM_ASSERT(f.isValid());
  Loaded p = load("plate_with_holes");
  auto r = p.kernel->section(p.handle, f, 0.0);
  CAM_ASSERT(r.ok());
  CAM_EXPECT(r.value().loops.size() == 3);
  for (const auto& l : r.value().loops) CAM_EXPECT(isClosed(l, 1e-9));
  // Each hole is an ellipse with semi-axes 4 and 4 / cos(a).
  const double ellipses = 2.0 * kHoleArea / std::cos(a);
  double holes = 0.0;
  for (const auto& l : r.value().loops)
    if (!isCounterClockwise(l)) holes -= signedArea(l);
  CAM_EXPECT_NEAR(holes, ellipses, 0.1);
  CAM_EXPECT_NEAR(area(r.value()), 100.0 * 20.0 - ellipses, 0.1);
}

CAM_TEST(OcctKernel, FacesAreCanonicallyNumberedAndDescribed) {
  Loaded p = load("plate_with_holes");
  auto f = p.kernel->faces(p.handle);
  CAM_ASSERT(f.ok());
  CAM_ASSERT(f.value().size() == 10);
  int cylinders = 0;
  for (std::size_t i = 0; i < f.value().size(); ++i) {
    const FaceInfo& fi = f.value()[i];
    CAM_EXPECT(fi.id.value == i + 1);
    if (fi.type == SurfaceType::kCylinder) {
      ++cylinders;
      CAM_EXPECT_NEAR(fi.radius, 4.0, 1e-9);
      CAM_EXPECT(fi.reversed);  // hole wall: material outside the cylinder
      CAM_EXPECT(nearlyEqual(fi.normalOrAxis, Vec3{0, 0, 1}, 1e-9) || nearlyEqual(fi.normalOrAxis, Vec3{0, 0, -1}, 1e-9));
    }
  }
  CAM_EXPECT(cylinders == 4);
  // Lowest faces first: face 1 is the bottom, with an outward normal pointing down.
  CAM_EXPECT(f.value()[0].type == SurfaceType::kPlane);
  CAM_EXPECT(nearlyEqual(f.value()[0].normalOrAxis, Vec3{0, 0, -1}, 1e-12));
  CAM_EXPECT_NEAR(f.value()[0].bounds.max.z, 0.0, 1e-9);
}

CAM_TEST(OcctKernel, TessellationIsClosedAndMapsEveryFace) {
  for (const char* name : {"box", "pocket_block", "plate_with_holes"}) {
    Loaded m = load(name);
    auto mesh = m.kernel->tessellate(m.handle, TessellationOptions{});
    CAM_ASSERT(mesh.ok());
    CAM_EXPECT(isStructurallyValid(mesh.value()));
    CAM_EXPECT(mesh.value().faceIds.size() == mesh.value().triangleCount());
    auto faces = m.kernel->faces(m.handle);
    CAM_ASSERT(faces.ok());
    std::set<std::uint64_t> seen;
    for (FaceId id : mesh.value().faceIds) seen.insert(id.value);
    CAM_EXPECT(seen.size() == faces.value().size());
    double faceArea = 0.0;
    for (const auto& fi : faces.value()) faceArea += fi.area;
    CAM_EXPECT_NEAR(surfaceArea(mesh.value()), faceArea, 1e-3 * faceArea);
    auto box = m.kernel->boundingBox(m.handle);
    CAM_ASSERT(box.ok());
    const Box3 bb = box.value();
    const double boxVolume = (bb.max.x - bb.min.x) * (bb.max.y - bb.min.y) * (bb.max.z - bb.min.z);
    CAM_EXPECT(signedVolume(mesh.value()) > 0.8 * boxVolume);  // outward-facing triangles
  }
}

CAM_TEST(OcctKernel, TessellationVolumeMatchesPart) {
  Loaded p = load("plate_with_holes");
  auto mesh = p.kernel->tessellate(p.handle, TessellationOptions{});
  CAM_ASSERT(mesh.ok());
  const double expected = (6000.0 - 4.0 * kHoleArea) * 10.0;
  CAM_EXPECT_NEAR(signedVolume(mesh.value()), expected, 1e-3 * expected);
  auto noIds = p.kernel->tessellate(p.handle, TessellationOptions{0.01, 0.5, false});
  CAM_ASSERT(noIds.ok());
  CAM_EXPECT(!noIds.value().hasFaceIds());
  auto bad = p.kernel->tessellate(p.handle, TessellationOptions{0.0, 0.5, true});
  CAM_EXPECT(!bad.ok() && bad.error().code == ErrorCode::kInvalidArgument);
}

// RFC 0005: names come from the STEP face entities and stay on the right faces after the
// canonical renumbering.
CAM_TEST(OcctKernel, FaceNamesFollowTheirFaces) {
  for (const char* part : {"pocket_block", "plate_with_holes"}) {
    Loaded l = load(part);
    auto faces = l.kernel->faces(l.handle);
    CAM_ASSERT(faces.ok());
    int floors = 0, walls = 0, holes = 0;
    for (const FaceInfo& f : faces.value()) {
      if (f.name == "pocket_floor") {
        ++floors;
        CAM_EXPECT(f.type == SurfaceType::kPlane);
        CAM_EXPECT_NEAR(f.bounds.min.z, 12.0, 1e-6);
        CAM_EXPECT_NEAR(f.bounds.max.z, 12.0, 1e-6);
      } else if (f.name == "pocket_wall") {
        ++walls;
        CAM_EXPECT(f.bounds.min.x >= 30.0 - 1e-6 && f.bounds.max.x <= 70.0 + 1e-6);
      } else if (f.name == "hole") {
        ++holes;
        CAM_EXPECT(f.type == SurfaceType::kCylinder);
        CAM_EXPECT_NEAR(f.radius, 4.0, 1e-6);
      } else if (f.name == "top") {
        CAM_EXPECT(f.normalOrAxis.z > 0.999);
      } else if (f.name == "side_xmax") {
        CAM_EXPECT_NEAR(f.bounds.min.x, 100.0, 1e-6);
      }
    }
    const bool pocket = std::string(part) == "pocket_block";
    CAM_EXPECT(floors == (pocket ? 1 : 0));
    CAM_EXPECT(walls == (pocket ? 8 : 0));
    CAM_EXPECT(holes == (pocket ? 0 : 4));
  }
}

CAM_TEST(OcctKernel, LoadsIges) {
  // Convert the STEP fixture to IGES, then load that through the kernel.
  STEPControl_Reader step;
  CAM_ASSERT(step.ReadFile(stepPath("plate_with_holes").c_str()) == IFSelect_RetDone);
  CAM_ASSERT(step.TransferRoots() >= 1);
  const std::string iges = tempPath("plate_with_holes.igs").string();
  IGESControl_Controller::Init();
  Interface_Static::SetIVal("write.iges.brep.mode", 1);
  IGESControl_Writer writer("MM", 1);
  CAM_ASSERT(writer.AddShape(step.OneShape()));
  writer.ComputeModel();
  CAM_ASSERT(writer.Write(iges.c_str()));

  OcctGeometryKernel k;
  ImportReport report;
  auto h = k.load(iges, ImportOptions{}, &report);
  CAM_ASSERT(h.ok());
  auto f = k.faces(h.value());
  auto b = k.boundingBox(h.value());
  CAM_ASSERT(f.ok() && b.ok());
  CAM_EXPECT(f.value().size() == 10);
  CAM_EXPECT(nearlyEqual(b.value().max, Vec3{100, 60, 10}, 1e-6));
  for (const FaceInfo& fi : f.value()) CAM_EXPECT(fi.name.empty());  // IGES names are not read
  auto s = k.section(h.value(), Frame::identity(), 5.0);
  CAM_ASSERT(s.ok());
  CAM_EXPECT(s.value().loops.size() == 5);
}

CAM_TEST(OcctKernel, LoadErrors) {
  OcctGeometryKernel k;
  auto missing = k.load(tempPath("missing.step").string(), ImportOptions{});
  CAM_EXPECT(!missing.ok() && missing.error().code == ErrorCode::kNotFound);

  const std::string txt = tempPath("model.txt").string();
  std::ofstream(txt) << "not a model\n";
  auto unknown = k.load(txt, ImportOptions{});
  CAM_EXPECT(!unknown.ok() && unknown.error().code == ErrorCode::kUnsupported);

  const std::string garbage = tempPath("garbage.step").string();
  std::ofstream(garbage) << "this is not ISO-10303-21\n";
  auto bad = k.load(garbage, ImportOptions{});
  CAM_EXPECT(!bad.ok() && bad.error().code == ErrorCode::kParse);

  ImportOptions scaled;
  scaled.unitScaleToMm = 25.4;
  auto unsupported = k.load(stepPath("box"), scaled);
  CAM_EXPECT(!unsupported.ok() && unsupported.error().code == ErrorCode::kUnsupported);

  auto f = k.faces(ModelHandle{12345});
  CAM_EXPECT(!f.ok() && f.error().code == ErrorCode::kNotFound);
  Frame skew;
  skew.x = {1, 1, 0};
  auto h = k.load(stepPath("box"), ImportOptions{});
  CAM_ASSERT(h.ok());
  auto s = k.section(h.value(), skew, 1.0);
  CAM_EXPECT(!s.ok() && s.error().code == ErrorCode::kInvalidArgument);
}

CAM_TEST(OcctKernel, CleanFixtureNeedsNoHealing) {
  OcctGeometryKernel k;
  ImportReport report;
  report.warnings.push_back("stale");
  auto h = k.load(stepPath("pocket_block"), ImportOptions{}, &report);
  CAM_ASSERT(h.ok());
  for (const auto& w : report.warnings) testing::reportFailure(__FILE__, __LINE__, "unexpected warning: " + w);
}

CAM_TEST(OcctKernel, ConcurrentQueriesAgree) {
  Loaded p = load("pocket_block");
  constexpr int kThreads = 4;
  std::vector<double> areas(kThreads, 0.0);
  std::vector<std::size_t> triangles(kThreads, 0);
  std::vector<std::thread> threads;
  for (int t = 0; t < kThreads; ++t) {
    threads.emplace_back([&, t] {
      auto s = p.kernel->section(p.handle, Frame::identity(), 15.0);
      auto m = p.kernel->tessellate(p.handle, TessellationOptions{});
      if (s.ok()) areas[t] = area(s.value());
      if (m.ok()) triangles[t] = m.value().triangleCount();
    });
  }
  for (auto& th : threads) th.join();
  for (int t = 0; t < kThreads; ++t) {
    CAM_EXPECT(areas[t] > 0.0 && areas[t] == areas[0]);
    CAM_EXPECT(triangles[t] > 0 && triangles[t] == triangles[0]);
  }
}

int main(int argc, char** argv) {
  auto models = conformance::referenceModels("", "");
  for (auto& m : models) m.uri = stepPath(m.name);
  conformance::registerGeometryKernelSuite("occt", [] { return std::make_unique<OcctGeometryKernel>(); }, models);
  return testing::runAllTests(argc, argv);
}
