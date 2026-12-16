// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
#include "engine/fakes/fake_geometry_kernel.h"

#include <cmath>

#include "engine/types/units.h"

namespace cam::fakes {
namespace {

constexpr double kBoxX = 100.0, kBoxY = 60.0, kBoxZ = 20.0;
constexpr double kPlateZ = 10.0;
constexpr double kPocketX0 = 30.0, kPocketX1 = 70.0, kPocketY0 = 20.0, kPocketY1 = 40.0;
constexpr double kPocketR = 5.0, kPocketFloor = 12.0;
constexpr double kHoleR = 4.0;
const Vec2 kHoles[4] = {{15.0, 15.0}, {85.0, 15.0}, {85.0, 45.0}, {15.0, 45.0}};

double topOf(FakeGeometryKernel::Part p) {
  return p == FakeGeometryKernel::Part::kPlateWithHoles ? kPlateZ : kBoxZ;
}

FaceInfo planar(std::uint64_t id, Vec3 n, Vec3 pt, double area, Box3 b, const char* name) {
  FaceInfo f;
  f.id = FaceId{id};
  f.name = name;
  f.type = SurfaceType::kPlane;
  f.normalOrAxis = n;
  f.point = pt;
  f.area = area;
  f.bounds = b;
  return f;
}

FaceInfo cylinder(std::uint64_t id, Vec3 axisPoint, double r, double area, Box3 b, bool reversed,
                  const char* name) {
  FaceInfo f;
  f.id = FaceId{id};
  f.name = name;
  f.type = SurfaceType::kCylinder;
  f.normalOrAxis = {0, 0, 1};
  f.point = axisPoint;
  f.radius = r;
  f.area = area;
  f.bounds = b;
  f.reversed = reversed;  // material outside the cylinder (holes, pocket corners)
  return f;
}

void addBlockSides(std::vector<FaceInfo>& out, std::uint64_t& id, double h) {
  const double X = kBoxX, Y = kBoxY;
  out.push_back(planar(id++, {0, -1, 0}, {0, 0, 0}, X * h, Box3{{0, 0, 0}, {X, 0, h}}, "side_ymin"));
  out.push_back(planar(id++, {1, 0, 0}, {X, 0, 0}, Y * h, Box3{{X, 0, 0}, {X, Y, h}}, "side_xmax"));
  out.push_back(planar(id++, {0, 1, 0}, {0, Y, 0}, X * h, Box3{{0, Y, 0}, {X, Y, h}}, "side_ymax"));
  out.push_back(planar(id++, {-1, 0, 0}, {0, 0, 0}, Y * h, Box3{{0, 0, 0}, {0, Y, h}}, "side_xmin"));
}

}  // namespace

KernelCapabilities FakeGeometryKernel::capabilities() const {
  KernelCapabilities c;
  c.importStep = false;
  c.importIges = false;
  c.tessellate = true;  // fake://box only
  c.section = true;
  c.faces = true;
  c.faceNames = true;
  return c;
}

Result<ModelHandle> FakeGeometryKernel::load(const std::string& uri, const ImportOptions&,
                                             ImportReport* report) {
  Part p;
  if (uri == "fake://box") p = Part::kBox;
  else if (uri == "fake://pocket_block") p = Part::kPocketBlock;
  else if (uri == "fake://plate_with_holes") p = Part::kPlateWithHoles;
  else return makeError(ErrorCode::kNotFound, "unknown fake model: " + uri);
  if (report) report->warnings.clear();
  const std::uint64_t h = next_++;
  models_[h] = p;
  return ModelHandle{h};
}

Status FakeGeometryKernel::unload(ModelHandle model) {
  if (models_.erase(model.value) == 0) return makeError(ErrorCode::kNotFound, "unknown model handle");
  return Status::Ok();
}

Result<FakeGeometryKernel::Part> FakeGeometryKernel::find(ModelHandle model) const {
  auto it = models_.find(model.value);
  if (it == models_.end()) return makeError(ErrorCode::kNotFound, "unknown model handle");
  return it->second;
}

Result<Box3> FakeGeometryKernel::boundingBox(ModelHandle model) const {
  auto p = find(model);
  if (!p.ok()) return p.error();
  return Box3{{0, 0, 0}, {kBoxX, kBoxY, topOf(p.value())}};
}

Result<std::vector<FaceInfo>> FakeGeometryKernel::faces(ModelHandle model) const {
  auto pr = find(model);
  if (!pr.ok()) return pr.error();
  const Part part = pr.value();
  std::vector<FaceInfo> out;
  std::uint64_t id = 1;
  const double h = topOf(part);
  const double fullTop = kBoxX * kBoxY;
  switch (part) {
    case Part::kBox: {
      out.push_back(planar(id++, {0, 0, -1}, {0, 0, 0}, fullTop, Box3{{0, 0, 0}, {kBoxX, kBoxY, 0}}, "bottom"));
      out.push_back(planar(id++, {0, 0, 1}, {0, 0, h}, fullTop, Box3{{0, 0, h}, {kBoxX, kBoxY, h}}, "top"));
      addBlockSides(out, id, h);
      break;
    }
    case Part::kPocketBlock: {
      const double w = kPocketX1 - kPocketX0, d = kPocketY1 - kPocketY0, r = kPocketR;
      const double pocketArea = w * d - (4.0 - kPi) * r * r;
      const double depth = kBoxZ - kPocketFloor;
      out.push_back(planar(id++, {0, 0, -1}, {0, 0, 0}, fullTop, Box3{{0, 0, 0}, {kBoxX, kBoxY, 0}}, "bottom"));
      out.push_back(planar(id++, {0, 0, 1}, {0, 0, h}, fullTop - pocketArea, Box3{{0, 0, h}, {kBoxX, kBoxY, h}}, "top"));
      addBlockSides(out, id, h);
      out.push_back(planar(id++, {0, 0, 1}, {0, 0, kPocketFloor}, pocketArea,
                           Box3{{kPocketX0, kPocketY0, kPocketFloor}, {kPocketX1, kPocketY1, kPocketFloor}},
                           "pocket_floor"));
      // Pocket walls (normals point into the pocket, i.e. away from material).
      out.push_back(planar(id++, {0, 1, 0}, {0, kPocketY0, 0}, (w - 2 * r) * depth,
                           Box3{{kPocketX0 + r, kPocketY0, kPocketFloor}, {kPocketX1 - r, kPocketY0, h}}, "pocket_wall"));
      out.push_back(planar(id++, {-1, 0, 0}, {kPocketX1, 0, 0}, (d - 2 * r) * depth,
                           Box3{{kPocketX1, kPocketY0 + r, kPocketFloor}, {kPocketX1, kPocketY1 - r, h}}, "pocket_wall"));
      out.push_back(planar(id++, {0, -1, 0}, {0, kPocketY1, 0}, (w - 2 * r) * depth,
                           Box3{{kPocketX0 + r, kPocketY1, kPocketFloor}, {kPocketX1 - r, kPocketY1, h}}, "pocket_wall"));
      out.push_back(planar(id++, {1, 0, 0}, {kPocketX0, 0, 0}, (d - 2 * r) * depth,
                           Box3{{kPocketX0, kPocketY0 + r, kPocketFloor}, {kPocketX0, kPocketY1 - r, h}}, "pocket_wall"));
      const Vec2 corners[4] = {{kPocketX1 - r, kPocketY0 + r}, {kPocketX1 - r, kPocketY1 - r},
                               {kPocketX0 + r, kPocketY1 - r}, {kPocketX0 + r, kPocketY0 + r}};
      for (const Vec2 c : corners) {
        out.push_back(cylinder(id++, {c.x, c.y, kPocketFloor}, r, 0.5 * kPi * r * depth,
                               Box3{{c.x - r, c.y - r, kPocketFloor}, {c.x + r, c.y + r, h}}, true,
                               "pocket_wall"));
      }
      break;
    }
    case Part::kPlateWithHoles: {
      const double holesArea = 4.0 * kPi * kHoleR * kHoleR;
      out.push_back(planar(id++, {0, 0, -1}, {0, 0, 0}, fullTop - holesArea, Box3{{0, 0, 0}, {kBoxX, kBoxY, 0}}, "bottom"));
      out.push_back(planar(id++, {0, 0, 1}, {0, 0, h}, fullTop - holesArea, Box3{{0, 0, h}, {kBoxX, kBoxY, h}}, "top"));
      addBlockSides(out, id, h);
      for (const Vec2 c : kHoles) {
        out.push_back(cylinder(id++, {c.x, c.y, 0}, kHoleR, 2.0 * kPi * kHoleR * h,
                               Box3{{c.x - kHoleR, c.y - kHoleR, 0}, {c.x + kHoleR, c.y + kHoleR, h}}, true,
                               "hole"));
      }
      break;
    }
  }
  return out;
}

Result<Mesh> FakeGeometryKernel::tessellate(ModelHandle model, const TessellationOptions& options) const {
  auto p = find(model);
  if (!p.ok()) return p.error();
  if (p.value() != Part::kBox) return makeError(ErrorCode::kUnsupported, "fake tessellation: box only");
  const double X = kBoxX, Y = kBoxY, Z = kBoxZ;
  Mesh m;
  m.vertices = {{0, 0, 0}, {X, 0, 0}, {X, Y, 0}, {0, Y, 0}, {0, 0, Z}, {X, 0, Z}, {X, Y, Z}, {0, Y, Z}};
  // Face order matches faces(): bottom, top, -Y, +X, +Y, -X.
  m.indices = {0, 2, 1, 0, 3, 2,   4, 5, 6, 4, 6, 7,   0, 1, 5, 0, 5, 4,
               1, 2, 6, 1, 6, 5,   2, 3, 7, 2, 7, 6,   3, 0, 4, 3, 4, 7};
  if (options.withFaceIds) {
    for (std::uint64_t f = 1; f <= 6; ++f) {
      m.faceIds.push_back(FaceId{f});
      m.faceIds.push_back(FaceId{f});
    }
  }
  return m;
}

Result<Region2D> FakeGeometryKernel::section(ModelHandle model, const Frame& frame, double z) const {
  auto pr = find(model);
  if (!pr.ok()) return pr.error();
  if (!nearlyEqual(frame.x, Vec3{1, 0, 0}, 1e-12) || !nearlyEqual(frame.y, Vec3{0, 1, 0}, 1e-12) ||
      !nearlyEqual(frame.z, Vec3{0, 0, 1}, 1e-12))
    return makeError(ErrorCode::kUnsupported, "fake section: translation-only frames");
  const Part part = pr.value();
  const Vec3 o = frame.origin;
  const double zModel = z + o.z;
  Region2D r;
  // Material occupies 0 <= z < top (half-open: a section exactly at the top face is empty).
  if (zModel < 0.0 || zModel >= topOf(part)) return r;
  const Vec2 shift{-o.x, -o.y};
  r.loops.push_back(makeRectangle(Vec2{0, 0} + shift, Vec2{kBoxX, kBoxY} + shift));
  if (part == Part::kPocketBlock && zModel >= kPocketFloor) {
    r.loops.push_back(reversed(makeRoundedRectangle(Vec2{kPocketX0, kPocketY0} + shift,
                                                    Vec2{kPocketX1, kPocketY1} + shift, kPocketR)));
  }
  if (part == Part::kPlateWithHoles) {
    for (const Vec2 c : kHoles) r.loops.push_back(reversed(makeCircle(c + shift, kHoleR)));
  }
  return r;
}

}  // namespace cam::fakes
