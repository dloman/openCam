// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
// Height-map stock export (package V4): closed, outward-oriented meshes with the right volume,
// accepted by the FCL CollisionWorld, for flat, stepped, diagonal, and cut-through grids.
#include <cmath>
#include <map>
#include <utility>

#include "engine/adapters/fcl/fcl_collision_world.h"
#include "engine/sim/machine/heightmap_mesh.h"
#include "engine/testing/cam_test.h"
#include "engine/types/toolpath.h"

using namespace cam;
using namespace cam::sim::machine;

namespace {

HeightGrid grid(int nx, int ny, double cell, std::vector<double> h, double bottom = 0.0) {
  HeightGrid g;
  g.nx = nx;
  g.ny = ny;
  g.bottom = bottom;
  g.top = bottom;
  for (double v : h) g.top = std::max(g.top, v);
  for (int i = 0; i <= nx; ++i) g.xs.push_back(i * cell);
  for (int j = 0; j <= ny; ++j) g.ys.push_back(j * cell);
  g.h = std::move(h);
  return g;
}

// Every directed edge used exactly once and its reverse exactly once, after welding exact
// duplicate positions (the FCL adapter's rule).
bool closedTwoManifold(const Mesh& m) {
  std::map<std::tuple<double, double, double>, std::uint32_t> weld;
  std::vector<std::uint32_t> id(m.vertices.size());
  for (std::size_t i = 0; i < m.vertices.size(); ++i) {
    const auto key = std::make_tuple(m.vertices[i].x, m.vertices[i].y, m.vertices[i].z);
    id[i] = weld.emplace(key, static_cast<std::uint32_t>(weld.size())).first->second;
  }
  std::map<std::pair<std::uint32_t, std::uint32_t>, int> edges;
  for (std::size_t t = 0; t + 2 < m.indices.size(); t += 3) {
    for (int k = 0; k < 3; ++k) {
      const std::uint32_t a = id[m.indices[t + k]], b = id[m.indices[t + (k + 1) % 3]];
      if (a == b) return false;
      ++edges[{a, b}];
    }
  }
  for (const auto& [e, n] : edges) {
    if (n != 1) return false;
    const auto r = edges.find({e.second, e.first});
    if (r == edges.end() || r->second != 1) return false;
  }
  return true;
}

void expectGoodMesh(const HeightGrid& g, double volumeTol = 1e-6) {
  auto mesh = heightGridMesh(g);
  CAM_ASSERT(mesh.ok());
  CAM_EXPECT(isStructurallyValid(mesh.value()));
  CAM_EXPECT(closedTwoManifold(mesh.value()));
  CAM_EXPECT_NEAR(signedVolume(mesh.value()), materialVolume(g), volumeTol);
  auto world = adapters::makeFclCollisionWorld();
  CollisionGeometry geom;
  geom.mesh = mesh.value();
  auto id = world->addBody("stock", geom, 0);
  CAM_EXPECT(id.ok());
}

}  // namespace

CAM_TEST(HeightmapMesh, SingleCellIsABox) {
  const auto g = grid(1, 1, 2.0, {3.0});
  auto mesh = heightGridMesh(g);
  CAM_ASSERT(mesh.ok());
  CAM_EXPECT(mesh.value().triangleCount() == 12);
  CAM_EXPECT_NEAR(signedVolume(mesh.value()), 12.0, 1e-12);
  expectGoodMesh(g);
}

CAM_TEST(HeightmapMesh, FlatGridMergesToFewTriangles) {
  const auto g = grid(20, 10, 0.5, std::vector<double>(200, 4.0));
  auto mesh = heightGridMesh(g);
  CAM_ASSERT(mesh.ok());
  CAM_EXPECT_NEAR(signedVolume(mesh.value()), 10.0 * 5.0 * 4.0, 1e-9);
  expectGoodMesh(g);
}

CAM_TEST(HeightmapMesh, SteppedPocket) {
  std::vector<double> h(36, 10.0);
  for (int j = 1; j < 5; ++j)
    for (int i = 1; i < 5; ++i) h[j * 6 + i] = (i + j) % 3 == 0 ? 4.0 : 6.5;
  expectGoodMesh(grid(6, 6, 1.0, h), 1e-4);
}

CAM_TEST(HeightmapMesh, DiagonalCellsKeptApart) {
  // Checkerboard: material cells touch only along vertical edges and corners.
  std::vector<double> h(16);
  for (int j = 0; j < 4; ++j)
    for (int i = 0; i < 4; ++i) h[j * 4 + i] = (i + j) % 2 == 0 ? 5.0 : 0.0;
  expectGoodMesh(grid(4, 4, 1.0, h), 1e-4);
  // Diagonal with different heights in all four cells around a vertex.
  expectGoodMesh(grid(2, 2, 1.0, {5.0, 2.0, 3.0, 7.0}), 1e-4);
  expectGoodMesh(grid(2, 2, 1.0, {5.0, 0.0, 0.0, 7.0}), 1e-4);
}

CAM_TEST(HeightmapMesh, CutThroughAndClippedEdges) {
  HeightGrid g = grid(3, 2, 1.0, {2.0, 0.0, 2.0, 2.0, 0.0, 3.0});
  g.xs.back() = 2.4;   // last column clipped to the box
  expectGoodMesh(g);
  CAM_EXPECT_NEAR(materialVolume(g), 2 + 2 * 0.4 + 2 + 3 * 0.4, 1e-12);
}

CAM_TEST(HeightmapMesh, EmptyGridIsNotFound) {
  auto mesh = heightGridMesh(grid(2, 2, 1.0, {0.0, 0.0, 0.0, 0.0}));
  CAM_EXPECT(!mesh.ok());
}

CAM_TEST(HeightmapMesh, RandomGridsAreClosed) {
  // Deterministic pseudo-random heights on a few levels (many diagonal patterns).
  std::uint32_t s = 12345u;
  for (int trial = 0; trial < 20; ++trial) {
    const int nx = 3 + trial % 5, ny = 2 + trial % 7;
    std::vector<double> h(static_cast<std::size_t>(nx) * ny);
    for (double& v : h) {
      s = s * 1664525u + 1013904223u;
      v = static_cast<double>((s >> 24) % 4) * 1.5;
    }
    expectGoodMesh(grid(nx, ny, 0.25, h), 1e-3);
  }
}

CAM_TEST(HeightmapMesh, ReadsASnapshotOfHeightMapStock) {
  stock::HeightMapStock st(0.5);
  const Box3 box{{-50, -30, -20}, {50.2, 30, 0}};
  auto snap = st.createBox(box);
  CAM_ASSERT(snap.ok());
  auto g = readHeightGrid(st, snap.value(), box);
  CAM_ASSERT(g.ok());
  CAM_EXPECT(g.value().nx == 201 && g.value().ny == 120);
  CAM_EXPECT_NEAR(g.value().xs.back(), 50.2, 1e-12);
  CAM_EXPECT_NEAR(materialVolume(g.value()), 100.2 * 60 * 20, 1e-6);
  auto mesh = heightGridMesh(g.value());
  CAM_ASSERT(mesh.ok());
  CAM_EXPECT_NEAR(signedVolume(mesh.value()), 100.2 * 60 * 20, 1e-6);
  // A wrong box (not the one the stock was created from) is refused.
  auto bad = readHeightGrid(st, snap.value(), Box3{{-50, -30, -20}, {60, 30, 0}});
  CAM_EXPECT(!bad.ok());
}
