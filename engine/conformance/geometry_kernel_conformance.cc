// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
#include "engine/conformance/geometry_kernel_conformance.h"

#include <algorithm>
#include <cmath>

#include "engine/testing/cam_test.h"
#include "engine/types/units.h"

namespace cam::conformance {

std::vector<ReferenceModel> referenceModels(const std::string& pre, const std::string& suf) {
  std::vector<ReferenceModel> out;
  {
    ReferenceModel m;
    m.name = "box";
    m.uri = pre + "box" + suf;
    m.bounds = Box3{{0, 0, 0}, {100, 60, 20}};
    m.faceCount = 6;
    m.totalFaceArea = 2 * (100 * 60 + 100 * 20 + 60 * 20);
    m.sections = {{10.0, 6000.0, 1}, {25.0, 0.0, 0}, {-1.0, 0.0, 0}};
    m.faceNames = {"bottom", "side_xmax", "side_xmin", "side_ymax", "side_ymin", "top"};
    out.push_back(m);
  }
  {
    ReferenceModel m;
    m.name = "pocket_block";
    m.uri = pre + "pocket_block" + suf;
    m.bounds = Box3{{0, 0, 0}, {100, 60, 20}};
    m.faceCount = 15;  // bottom, top, 4 sides, floor, 4 walls, 4 corner cylinders
    const double r = 5.0, pocket = 40 * 20 - (4.0 - kPi) * r * r, depth = 8.0;
    const double walls = 2 * (40 - 2 * r) * depth + 2 * (20 - 2 * r) * depth + 4 * 0.5 * kPi * r * depth;
    m.totalFaceArea = 6000 + (6000 - pocket) + 2 * (100 * 20 + 60 * 20) + pocket + walls;
    m.sections = {{6.0, 6000.0, 1}, {15.0, 6000.0 - pocket, 2}};
    m.faceNames = {"bottom",      "pocket_floor", "pocket_wall", "pocket_wall", "pocket_wall",
                   "pocket_wall", "pocket_wall", "pocket_wall", "pocket_wall", "pocket_wall",
                   "side_xmax", "side_xmin", "side_ymax", "side_ymin", "top"};
    out.push_back(m);
  }
  {
    ReferenceModel m;
    m.name = "plate_with_holes";
    m.uri = pre + "plate_with_holes" + suf;
    m.bounds = Box3{{0, 0, 0}, {100, 60, 10}};
    m.faceCount = 10;  // bottom, top, 4 sides, 4 holes
    const double holes = 4 * kPi * 16.0;
    m.totalFaceArea = 2 * (6000 - holes) + 2 * (100 * 10 + 60 * 10) + 4 * 2 * kPi * 4.0 * 10.0;
    m.sections = {{5.0, 6000.0 - holes, 5}};
    m.faceNames = {"bottom",    "hole",      "hole",      "hole",      "hole",
                   "side_xmax", "side_xmin", "side_ymax", "side_ymin", "top"};
    out.push_back(m);
  }
  return out;
}

void registerGeometryKernelSuite(const std::string& name, GeometryKernelFactory make,
                                 const std::vector<ReferenceModel>& models) {
  for (const auto& m : models) {
    const std::string p = "GeometryKernel[" + name + "]." + m.name + ".";

    testing::registerTest(p + "BoundingBox", [make, m] {
      auto k = make();
      auto h = k->load(m.uri, ImportOptions{});
      CAM_ASSERT(h.ok());
      auto b = k->boundingBox(h.value());
      CAM_ASSERT(b.ok());
      CAM_EXPECT(nearlyEqual(b.value().min, m.bounds.min, m.tolerance));
      CAM_EXPECT(nearlyEqual(b.value().max, m.bounds.max, m.tolerance));
    });

    testing::registerTest(p + "Faces", [make, m] {
      auto k = make();
      auto h = k->load(m.uri, ImportOptions{});
      CAM_ASSERT(h.ok());
      auto f = k->faces(h.value());
      CAM_ASSERT(f.ok());
      CAM_EXPECT(f.value().size() == m.faceCount);
      double total = 0.0;
      for (const auto& fi : f.value()) {
        CAM_EXPECT(fi.id.valid());
        total += fi.area;
      }
      CAM_EXPECT_NEAR(total, m.totalFaceArea, 1e-6 * m.totalFaceArea + m.tolerance);
    });

    testing::registerTest(p + "Sections", [make, m] {
      auto k = make();
      auto h = k->load(m.uri, ImportOptions{});
      CAM_ASSERT(h.ok());
      for (const auto& s : m.sections) {
        auto r = k->section(h.value(), Frame::identity(), s.z);
        CAM_ASSERT(r.ok());
        CAM_EXPECT(r.value().loops.size() == s.loops);
        CAM_EXPECT_NEAR(area(r.value()), s.area, 1e-6 * (s.area + 1.0) + m.tolerance);
        for (const auto& l : r.value().loops) CAM_EXPECT(isClosed(l, m.tolerance));
      }
    });

    testing::registerTest(p + "SectionInTranslatedFrame", [make, m] {
      auto k = make();
      auto h = k->load(m.uri, ImportOptions{});
      CAM_ASSERT(h.ok());
      // WCS at the model's top-front-left corner: z = -1 below top.
      const Frame wcs = Frame::translation({m.bounds.min.x, m.bounds.min.y, m.bounds.max.z});
      auto r = k->section(h.value(), wcs, -1.0);
      CAM_ASSERT(r.ok());
      const Box2 b = bounds(r.value());
      CAM_EXPECT_NEAR(b.min.x, 0.0, m.tolerance);
      CAM_EXPECT_NEAR(b.min.y, 0.0, m.tolerance);
    });

    testing::registerTest(p + "UnloadInvalidatesHandle", [make, m] {
      auto k = make();
      auto h = k->load(m.uri, ImportOptions{});
      CAM_ASSERT(h.ok());
      CAM_EXPECT(k->unload(h.value()).ok());
      auto b = k->boundingBox(h.value());
      CAM_EXPECT(!b.ok() && b.error().code == ErrorCode::kNotFound);
    });

    testing::registerTest(p + "FaceNames", [make, m] {
      auto k = make();
      if (!k->capabilities().faceNames) return;
      auto namesOf = [&] {
        std::vector<std::string> names;
        auto h = k->load(m.uri, ImportOptions{});
        CAM_EXPECT(h.ok());
        if (!h.ok()) return names;
        auto f = k->faces(h.value());
        CAM_EXPECT(f.ok());
        if (f.ok())
          for (const auto& fi : f.value()) names.push_back(fi.name);
        return names;
      };
      const std::vector<std::string> first = namesOf();
      std::vector<std::string> sorted = first;
      std::sort(sorted.begin(), sorted.end());
      CAM_EXPECT(sorted == m.faceNames);
      CAM_EXPECT(namesOf() == first);  // same names on the same FaceIds every load
    });

    testing::registerTest(p + "DeterministicFaceIds", [make, m] {
      auto k1 = make();
      auto k2 = make();
      auto h1 = k1->load(m.uri, ImportOptions{});
      auto h2 = k2->load(m.uri, ImportOptions{});
      CAM_ASSERT(h1.ok() && h2.ok());
      auto f1 = k1->faces(h1.value());
      auto f2 = k2->faces(h2.value());
      CAM_ASSERT(f1.ok() && f2.ok() && f1.value().size() == f2.value().size());
      for (std::size_t i = 0; i < f1.value().size(); ++i) CAM_EXPECT(f1.value()[i].id == f2.value()[i].id);
    });
  }

  const std::string p = "GeometryKernel[" + name + "].";
  testing::registerTest(p + "UnknownModelIsNotFound", [make] {
    auto k = make();
    auto h = k->load("does-not-exist", ImportOptions{});
    CAM_EXPECT(!h.ok());
  });
}

}  // namespace cam::conformance
