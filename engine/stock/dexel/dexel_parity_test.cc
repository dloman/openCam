// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
// Package V12: parity with the V2 height map for vertical tools (RFC 0010 section 3: the Z-grid
// dexel stock generalises the height map, and must agree with it within the stated resolution).
//
// Both stocks use the same cells. For every cell the dexel top must lie within the range of the
// height-map tops of the cell and its 8 neighbours (one cell of XY resolution: the two models
// decide differently for rays within a hair of the tool's edge, and the height map's arc chords
// are not conservative), widened by zTol in Z (1 um rounding, the erosion margin, the height
// map's sampled ball/bull minimum). The share of cells that agree to 1 um is printed and bounded.
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <string>

#include "engine/fixtures/fixtures.h"
#include "engine/stock/dexel/dexel_stock.h"
#include "engine/stock/heightmap/heightmap_stock.h"
#include "engine/testing/cam_test.h"

using namespace cam;
using cam::stock::HeightMapStock;
using cam::stock::dexel::DexelStock;

namespace {

ToolAssembly tool(CutterShape shape, double d, double corner = 0.0) {
  ToolAssembly t;
  t.cutter.shape = shape;
  t.cutter.diameter = d;
  t.cutter.cornerRadius = corner;
  t.cutter.fluteLength = 25.0;
  return t;
}

struct Case {
  std::string name;
  double resolution;
  Box3 box;
  std::vector<std::pair<Toolpath, ToolAssembly>> ops;
  double zTol;
  double minAgree;  // share of cells within agreeTol
  double agreeTol = 1.1e-3;
};

void runCase(const Case& c) {
  HeightMapStock hm(c.resolution);
  DexelStock dx(c.resolution, c.resolution / 64.0);
  auto h = hm.createBox(c.box);
  auto d = dx.createBox(c.box);
  CAM_ASSERT(h.ok() && d.ok());
  SnapshotId hs = h.value(), ds = d.value();
  for (const auto& [tp, t] : c.ops) {
    auto hr = hm.remove(hs, tp, t);
    auto dr = dx.remove(ds, tp, t);
    CAM_ASSERT(hr.ok() && dr.ok());
    hs = hr.value().snapshot;
    ds = dr.value().snapshot;
  }
  auto hg = hm.snapshotGrid(hs);
  auto dg = dx.snapshotGrid(ds);
  CAM_ASSERT(hg.ok() && dg.ok());
  const auto& H = *hg.value();
  const auto& D = *dg.value();
  CAM_ASSERT(H.nx == D.nx && H.ny == D.ny);
  long agree = 0, total = 0, bad = 0, cut = 0;
  for (int j = 0; j < H.ny; ++j)
    for (int i = 0; i < H.nx; ++i) {
      const auto segs = D.ray(i, j);
      const double dt = segs.empty() ? D.bottom : stock::dexel::toMm(segs.back().hi);
      CAM_EXPECT(segs.size() <= 1);  // vertical tools never leave material above a cut
      double lo = 1e300, hi = -1e300;
      for (int dj = -1; dj <= 1; ++dj)
        for (int di = -1; di <= 1; ++di) {
          const int ii = std::clamp(i + di, 0, H.nx - 1), jj = std::clamp(j + dj, 0, H.ny - 1);
          lo = std::min(lo, H.at(ii, jj));
          hi = std::max(hi, H.at(ii, jj));
        }
      ++total;
      if (H.at(i, j) < c.box.max.z - 1e-9) ++cut;
      if (std::fabs(dt - H.at(i, j)) <= c.agreeTol) ++agree;
      if (!(dt >= lo - c.zTol && dt <= hi + c.zTol)) {
        if (++bad <= 5)
          std::printf("  %s: cell (%d, %d) dexel %.6f height map %.6f (neighbours %.6f .. %.6f)\n", c.name.c_str(), i, j,
                      dt, H.at(i, j), lo, hi);
      }
    }
  const double share = static_cast<double>(agree) / total;
  std::printf("  parity %s: %ld cells (%ld cut), %.4f%% within %.4f mm, %ld outside the neighbourhood\n",
              c.name.c_str(), total, cut, 100.0 * share, c.agreeTol, bad);
  CAM_EXPECT(bad == 0);
  CAM_EXPECT(share >= c.minAgree);
  CAM_EXPECT(cut > total / 50);
}

Toolpath zigzag(double z0, double z1, double step, double x0, double x1, double y0, double y1) {
  Toolpath tp;
  tp.start = {x0, y0, 5.0};
  tp.moves.push_back(LinearMove{{x0, y0, z0}, 300.0, MoveType::kPlunge});
  bool fwd = true;
  int row = 0;
  for (double y = y0; y <= y1 + 1e-9; y += step, ++row) {
    const double z = z0 + (z1 - z0) * row / std::max(1.0, (y1 - y0) / step);
    if (y > y0) tp.moves.push_back(LinearMove{{fwd ? x0 : x1, y, z}, 1000.0, MoveType::kCutting});
    tp.moves.push_back(LinearMove{{fwd ? x1 : x0, y, z}, 1000.0, MoveType::kCutting});
    fwd = !fwd;
  }
  tp.moves.push_back(LinearMove{{fwd ? x0 : x1, y1, 5.0}, 0.0, MoveType::kRapid});
  return tp;
}

// Raster with a wavy depth: short moves whose z changes (ramps), as a 3D finishing pass.
Toolpath wavyRaster(double x0, double x1, double y0, double y1, double step, double dx) {
  Toolpath tp;
  tp.start = {x0, y0, 5.0};
  for (double y = y0; y <= y1 + 1e-9; y += step) {
    tp.moves.push_back(LinearMove{{x0, y, 5.0}, 0.0, MoveType::kRapid});
    for (double x = x0; x <= x1 + 1e-9; x += dx) {
      const double z = -3.0 + 1.5 * std::sin(0.11 * x) * std::cos(0.07 * y);  // test data only
      tp.moves.push_back(LinearMove{{x, y, z}, 1200.0, MoveType::kCutting});
    }
    tp.moves.push_back(LinearMove{{x1, y, 5.0}, 0.0, MoveType::kRapid});
  }
  return tp;
}

Toolpath pecks(const std::vector<Vec2>& at, double depth) {
  Toolpath tp;
  tp.start = {at.front().x, at.front().y, 5.0};
  for (Vec2 p : at) {
    tp.moves.push_back(LinearMove{{p.x, p.y, 2.0}, 0.0, MoveType::kRapid});
    tp.moves.push_back(LinearMove{{p.x, p.y, depth}, 200.0, MoveType::kPlunge});
    tp.moves.push_back(LinearMove{{p.x, p.y, 2.0}, 0.0, MoveType::kRapid});
  }
  return tp;
}

}  // namespace

CAM_TEST(DexelParity, FlatContourAndPocket) {
  Case c{"flat contour + pocket", 0.5, Box3{{-20, -20, -20}, {120, 80, 0}}, {}, 1.0e-3 + 2e-5, 0.99};
  c.ops.push_back({fixtures::rectangleContourToolpath(), fixtures::flatEndMill10().assembly});
  c.ops.push_back({zigzag(-3.0, -6.0, 4.0, 10.0, 90.0, 5.0, 55.0), tool(CutterShape::kFlat, 6)});
  runCase(c);
}

CAM_TEST(DexelParity, BallWavyRaster) {
  Case c{"ball wavy raster", 0.25, Box3{{0, 0, -15}, {60, 40, 0}}, {}, 0.01, 0.99};
  c.ops.push_back({wavyRaster(5, 55, 5, 35, 1.5, 2.0), tool(CutterShape::kBall, 8)});
  runCase(c);
}

CAM_TEST(DexelParity, BullPocketRamps) {
  // The dexel bull corner is an inscribed polyline (sagitta <= resolution / 64 here).
  Case c{"bull pocket ramps", 0.25, Box3{{0, 0, -15}, {60, 40, 0}}, {}, 0.01, 0.98, 1.1e-3 + 0.25 / 64.0};
  c.ops.push_back({zigzag(-1.0, -5.0, 3.0, 8.0, 52.0, 6.0, 34.0), tool(CutterShape::kBull, 10, 2)});
  runCase(c);
}

CAM_TEST(DexelParity, SpotAndDrill) {
  Case c{"spot + drill", 0.25, Box3{{0, 0, -30}, {60, 40, 0}}, {}, 1.0e-3 + 2e-5, 0.99};
  const std::vector<Vec2> holes{{10.1, 10.2}, {30.0, 20.0}, {47.3, 31.9}};
  c.ops.push_back({pecks(holes, -2.0), fixtures::spotDrill10().assembly});
  c.ops.push_back({pecks(holes, -18.0), fixtures::drill6_8().assembly});
  runCase(c);
}
