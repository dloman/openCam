// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
// Benchmark library checks (package B1): every benchmark part loads through the OCCT
// GeometryKernel in mm, and the modelled parts match their documented dimensions.
//
// The modelled parts (benchmarks/iso10791_7, benchmarks/nas979) are checked analytically,
// independent of make_benchmark_parts.cc: bounding box, horizontal section areas at every
// level (sections keep true arcs, so these are exact to 1e-6 relative), the inclined faces'
// angles, and the tessellated volume. The NIST models are checked for a clean load, their size
// after unit conversion (they are in mm, inch, and cm), and a closed, outward mesh.

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <numbers>
#include <string>
#include <utility>
#include <vector>

#include "engine/adapters/occt/occt_geometry_kernel.h"
#include "engine/testing/cam_test.h"
#include "engine/testing/data_file.h"

namespace cam {
namespace {

using adapters::OcctGeometryKernel;
constexpr double kPi = std::numbers::pi;
constexpr double kDeg = kPi / 180.0;

struct Loaded {
  OcctGeometryKernel kernel;
  ModelHandle handle{};
  ImportReport report;
};

void load(Loaded& l, const std::string& workspacePath) {
  auto h = l.kernel.load(testing::dataFilePath(workspacePath), ImportOptions{}, &l.report);
  if (!h.ok()) std::fprintf(stderr, "%s: %s\n", workspacePath.c_str(), h.error().message.c_str());
  CAM_ASSERT(h.ok());
  l.handle = h.value();
}

double sectionArea(const Loaded& l, double z) {
  auto r = l.kernel.section(l.handle, Frame::identity(), z);
  CAM_EXPECT(r.ok());
  return r.ok() ? area(r.value()) : -1.0;
}

double circleArea(double d) { return kPi * d * d / 4.0; }

void expectBox(const Box3& b, Vec3 lo, Vec3 hi, double tol) {
  CAM_EXPECT_NEAR(b.min.x, lo.x, tol);
  CAM_EXPECT_NEAR(b.min.y, lo.y, tol);
  CAM_EXPECT_NEAR(b.min.z, lo.z, tol);
  CAM_EXPECT_NEAR(b.max.x, hi.x, tol);
  CAM_EXPECT_NEAR(b.max.y, hi.y, tol);
  CAM_EXPECT_NEAR(b.max.z, hi.z, tol);
}

// --- ISO 10791-7 M1 (dimensions as documented in benchmarks/README.md) ---

struct M1 {
  const char* file;
  double side, circle, diamond, holeOffset, bore, counterbore, holeStep, base;
};
constexpr double kStep = 6.0;

const M1 kM1[] = {
    {"benchmarks/iso10791_7/m1_80.step", 80, 54, 55, 26, 13, 14, 6, 25},
    {"benchmarks/iso10791_7/m1_160.step", 160, 108, 110, 52, 26, 28, 6, 40},
    {"benchmarks/iso10791_7/m1_320.step", 320, 218, 220, 100, 43, 45, 10, 60},
};

using Poly = std::vector<std::pair<double, double>>;

double polyArea(const Poly& p) {
  double a = 0.0;
  for (std::size_t i = 0; i < p.size(); ++i) {
    const auto& [x0, y0] = p[i];
    const auto& [x1, y1] = p[(i + 1) % p.size()];
    a += x0 * y1 - x1 * y0;
  }
  return a / 2.0;
}

// Sutherland-Hodgman: clip polygon p by the convex counter-clockwise polygon c.
Poly clip(Poly p, const Poly& c) {
  for (std::size_t i = 0; i < c.size(); ++i) {
    const auto [ax, ay] = c[i];
    const auto [bx, by] = c[(i + 1) % c.size()];
    auto side = [&](std::pair<double, double> q) { return (bx - ax) * (q.second - ay) - (by - ay) * (q.first - ax); };
    Poly out;
    for (std::size_t j = 0; j < p.size(); ++j) {
      const auto cur = p[j], next = p[(j + 1) % p.size()];
      const double sc = side(cur), sn = side(next);
      if (sc >= 0) out.push_back(cur);
      if ((sc >= 0) != (sn >= 0)) {
        const double t = sc / (sc - sn);
        out.emplace_back(cur.first + t * (next.first - cur.first), cur.second + t * (next.second - cur.second));
      }
    }
    p = out;
  }
  return p;
}

Poly slopedSquare(double s) {
  const double t = std::tan(3.0 * kDeg), p = s * t / (1.0 + t);
  return {{p, p}, {s, 0}, {s, s}, {0, s}};
}

Poly diamond(const M1& m) {
  const double c = m.side / 2.0, h = m.diamond / 2.0, a = 30.0 * kDeg;
  Poly d;
  for (const auto& [u, v] : Poly{{-h, -h}, {h, -h}, {h, h}, {-h, h}}) {
    d.emplace_back(c + u * std::cos(a) - v * std::sin(a), c + u * std::sin(a) + v * std::cos(a));
  }
  return d;
}

CAM_TEST(BenchmarkParts, M1BoundingBoxes) {
  for (const M1& m : kM1) {
    Loaded l;
    load(l, m.file);
    CAM_EXPECT(l.report.warnings.empty());
    auto b = l.kernel.boundingBox(l.handle);
    CAM_ASSERT(b.ok());
    expectBox(b.value(), {0, 0, 0}, {m.side, m.side, m.base + 3 * kStep}, 1e-6);
  }
}

CAM_TEST(BenchmarkParts, M1SectionAreasMatchEveryLevel) {
  for (const M1& m : kM1) {
    Loaded l;
    load(l, m.file);
    const double s = m.side, bore = circleArea(m.bore);
    const double sloped = polyArea(slopedSquare(s));
    const double trimmedDiamond = polyArea(clip(diamond(m), slopedSquare(s)));
    const double cases[][2] = {
        {m.base / 2.0, s * s - bore},                                       // base
        {m.base + 3.0, sloped - bore - 4.0 * circleArea(m.counterbore)},    // 3 degree profile
        {m.base + 9.0, trimmedDiamond - bore},                              // turned square
        {m.base + 15.0, circleArea(m.circle) - bore},                       // circle
    };
    for (const auto& [z, expected] : cases) CAM_EXPECT_NEAR(sectionArea(l, z), expected, 1e-6 * expected);
    // Below the counterbores the holes are the bore diameter.
    const double zBore = m.base + kStep - 1.5 * m.holeStep;
    const double expectedBore = (zBore < m.base ? s * s : sloped) - bore - 4.0 * circleArea(m.bore);
    CAM_EXPECT_NEAR(sectionArea(l, zBore), expectedBore, 1e-6 * expectedBore);
    // The trimmed corner is small: the turned square loses under 0.1 percent of its area.
    CAM_EXPECT(trimmedDiamond < m.diamond * m.diamond);
    CAM_EXPECT(trimmedDiamond > 0.999 * m.diamond * m.diamond);
  }
}

CAM_TEST(BenchmarkParts, M1InclinedFacesAreAt3And30Degrees) {
  for (const M1& m : kM1) {
    Loaded l;
    load(l, m.file);
    auto faces = l.kernel.faces(l.handle);
    CAM_ASSERT(faces.ok());
    int slope3 = 0, turned30 = 0, cylinders = 0;
    for (const FaceInfo& f : faces.value()) {
      if (f.type == SurfaceType::kCylinder) ++cylinders;
      if (f.type != SurfaceType::kPlane || std::abs(f.normalOrAxis.z) > 1e-9) continue;
      const double deg = std::atan2(f.normalOrAxis.y, f.normalOrAxis.x) / kDeg;
      auto near = [&](double a) { return std::abs(std::remainder(deg - a, 360.0)) < 1e-6; };
      if (near(180.0 + 3.0) || near(-90.0 - 3.0)) ++slope3;    // faces F and I
      for (double a : {30.0, 120.0, 210.0, 300.0}) {
        if (near(a - 90.0)) ++turned30;
      }
    }
    CAM_EXPECT(slope3 == 2);
    CAM_EXPECT(turned30 >= 4);         // four sides of the turned square (+ its trimmed corner)
    CAM_EXPECT(cylinders >= 10);       // circle, centre bore, 4 x (counterbore + bore)
  }
}

CAM_TEST(BenchmarkParts, M1TessellatedVolume) {
  for (const M1& m : kM1) {
    Loaded l;
    load(l, m.file);
    auto mesh = l.kernel.tessellate(l.handle, TessellationOptions{0.002, 0.2, false});
    CAM_ASSERT(mesh.ok());
    const double s = m.side, top = m.base + 3 * kStep;
    const double expected = s * s * m.base + polyArea(slopedSquare(s)) * kStep +
                            polyArea(clip(diamond(m), slopedSquare(s))) * kStep +
                            circleArea(m.circle) * kStep - circleArea(m.bore) * top -
                            4.0 * (circleArea(m.counterbore) + circleArea(m.bore)) * m.holeStep;
    CAM_EXPECT_NEAR(signedVolume(mesh.value()), expected, 1e-4 * expected);
  }
}

// --- NAS 979 cone frustum ---

CAM_TEST(BenchmarkParts, ConeFrustum) {
  Loaded l;
  load(l, "benchmarks/nas979/cone_frustum.step");
  const double r1 = 127.0, h = 50.8, r2 = r1 - h * std::tan(15.0 * kDeg);
  auto b = l.kernel.boundingBox(l.handle);
  CAM_ASSERT(b.ok());
  expectBox(b.value(), {-r1, -r1, 0}, {r1, r1, h}, 1e-6);
  for (double z : {0.25 * h, 0.5 * h, 0.75 * h}) {
    const double r = r1 + (r2 - r1) * z / h;
    CAM_EXPECT_NEAR(sectionArea(l, z), kPi * r * r, 1e-6 * kPi * r * r);
  }
  auto faces = l.kernel.faces(l.handle);
  CAM_ASSERT(faces.ok());
  int cones = 0;
  for (const FaceInfo& f : faces.value()) cones += f.type == SurfaceType::kCone;
  CAM_EXPECT(cones == 1);
  auto mesh = l.kernel.tessellate(l.handle, TessellationOptions{0.002, 0.2, false});
  CAM_ASSERT(mesh.ok());
  const double volume = kPi * h / 3.0 * (r1 * r1 + r1 * r2 + r2 * r2);
  CAM_EXPECT_NEAR(signedVolume(mesh.value()), volume, 1e-4 * volume);
}

// --- NIST CTC/FTC models (geometry-only AP203) ---

struct Nist {
  const char* name;
  double dx, dy, dz;  // bounding box size in mm after unit conversion
};

// Sizes measured through this adapter and checked against NIST's drawings (hole diameters
// against overall length); the files declare mm (CTC-01, -02, -04, FTC-08, -10, -11), inch
// (CTC-03, -05, FTC-06, -09) and cm (FTC-07).
const Nist kNist[] = {
    {"nist_ctc_01", 1170.0, 650.0, 150.0},   {"nist_ctc_02", 680.0, 860.0, 400.0},
    {"nist_ctc_03", 419.1, 550.215, 162.68}, {"nist_ctc_04", 500.0, 780.0, 130.604},
    {"nist_ctc_05", 527.05, 558.8, 482.6},   {"nist_ftc_06", 304.8, 106.68, 247.65},
    {"nist_ftc_07", 311.606, 135.89, 222.706}, {"nist_ftc_08", 311.595, 222.695, 48.26},
    {"nist_ftc_09", 190.5, 3.038, 279.4},    {"nist_ftc_10", 158.0, 31.0, 75.0},
    {"nist_ftc_11", 63.0, 63.0, 3.0},
};

CAM_TEST(BenchmarkParts, NistModelsLoadInMillimetres) {
  for (const Nist& n : kNist) {
    Loaded l;
    load(l, std::string("third_party/nist_pmi_models/step/") + n.name + ".stp");
    auto b = l.kernel.boundingBox(l.handle);
    CAM_ASSERT(b.ok());
    const Box3 bb = b.value();
    const double dx = bb.max.x - bb.min.x, dy = bb.max.y - bb.min.y, dz = bb.max.z - bb.min.z;
    CAM_EXPECT_NEAR(dx, n.dx, 0.01);
    CAM_EXPECT_NEAR(dy, n.dy, 0.01);
    CAM_EXPECT_NEAR(dz, n.dz, 0.01);
    auto mesh = l.kernel.tessellate(l.handle, TessellationOptions{});
    CAM_ASSERT(mesh.ok());
    CAM_EXPECT(isStructurallyValid(mesh.value()));
    CAM_EXPECT(signedVolume(mesh.value()) > 0.0);
  }
}

}  // namespace
}  // namespace cam
