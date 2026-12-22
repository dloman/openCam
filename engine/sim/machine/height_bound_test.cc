// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
// HeightBound (package V4, level-1 stock test): never below the true maximum over the cells a
// rectangle meets, -infinity when it meets none, +infinity when it cannot answer.
#include <cmath>
#include <cstdint>
#include <limits>

#include "engine/sim/machine/height_bound.h"
#include "engine/testing/cam_test.h"

using namespace cam;
using namespace cam::sim::machine;

namespace {

// Deterministic generator (no std distributions: their output is not specified).
struct Lcg {
  std::uint64_t s;
  double unit() {
    s = s * 6364136223846793005ULL + 1442695040888963407ULL;
    return static_cast<double>(s >> 11) * (1.0 / 9007199254740992.0);
  }
};

HeightGrid grid(int nx, int ny, double cell, double lastX, double lastY, Lcg& g) {
  HeightGrid h;
  h.nx = nx;
  h.ny = ny;
  h.bottom = -20;
  h.top = 0;
  for (int i = 0; i <= nx; ++i) h.xs.push_back(i == nx ? (nx - 1) * cell + lastX : i * cell);
  for (int j = 0; j <= ny; ++j) h.ys.push_back(j == ny ? (ny - 1) * cell + lastY : j * cell);
  for (int k = 0; k < nx * ny; ++k) h.h.push_back(-20.0 * g.unit());
  return h;
}

// Exact maximum over cells meeting [x0, x1] x [y0, y1] (closed).
double brute(const HeightGrid& h, double x0, double x1, double y0, double y1) {
  double m = -std::numeric_limits<double>::infinity();
  for (int j = 0; j < h.ny; ++j)
    for (int i = 0; i < h.nx; ++i)
      if (h.xs[i] <= x1 && h.xs[i + 1] >= x0 && h.ys[j] <= y1 && h.ys[j + 1] >= y0) m = std::max(m, h.at(i, j));
  return m;
}

}  // namespace

CAM_TEST(HeightBound, NeverBelowTheTrueMaximum) {
  Lcg g{42};
  for (int trial = 0; trial < 20; ++trial) {
    const int nx = 1 + static_cast<int>(g.unit() * 700), ny = 1 + static_cast<int>(g.unit() * 90);
    const HeightGrid h = grid(nx, ny, 0.25, 0.25 * (0.1 + 0.9 * g.unit()), 0.25, g);
    const HeightBound b(h);
    CAM_ASSERT(b.valid());
    for (int q = 0; q < 200; ++q) {
      const double xa = -5 + (nx * 0.25 + 10) * g.unit(), xb = xa + 40 * g.unit() * g.unit();
      const double ya = -5 + (ny * 0.25 + 10) * g.unit(), yb = ya + 40 * g.unit() * g.unit();
      const double exact = brute(h, xa, xb, ya, yb), bound = b.maxOver(xa, xb, ya, yb);
      CAM_EXPECT(bound >= exact);
      if (std::isinf(exact)) CAM_EXPECT(std::isinf(bound) && bound < 0);   // no cell: none
    }
  }
}

CAM_TEST(HeightBound, ExactOnSmallRangesAndTouchingEdges) {
  Lcg g{7};
  const HeightGrid h = grid(64, 64, 1.0, 1.0, 1.0, g);
  const HeightBound b(h);
  // One cell: the finest level answers exactly.
  CAM_EXPECT(b.maxOver(10.2, 10.8, 20.2, 20.8) == h.at(10, 20));
  // A rectangle touching the boundary between two cells meets both.
  CAM_EXPECT(b.maxOver(11.0, 11.0, 20.5, 20.5) == std::max(h.at(10, 20), h.at(11, 20)));
  // Outside the grid: no cell.
  CAM_EXPECT(b.maxOver(70, 80, 0, 10) == -std::numeric_limits<double>::infinity());
  // Malformed rectangles and an invalid grid never say "far".
  const double nan = std::numeric_limits<double>::quiet_NaN();
  CAM_EXPECT(b.maxOver(nan, 1, 0, 1) == std::numeric_limits<double>::infinity());
  CAM_EXPECT(b.maxOver(5, 1, 0, 1) == std::numeric_limits<double>::infinity());
  CAM_EXPECT(HeightBound().maxOver(0, 1, 0, 1) == std::numeric_limits<double>::infinity());
  CAM_EXPECT(!HeightBound(HeightGrid{}).valid());
}

CAM_TEST(HeightBound, LargeRangesUseCoarseTilesConservatively) {
  Lcg g{9};
  HeightGrid h = grid(1500, 900, 0.25, 0.25, 0.25, g);
  h.h[static_cast<std::size_t>(450) * 1500 + 700] = 5.0;   // one tall cell
  const HeightBound b(h);
  CAM_EXPECT(b.maxOver(0, 375, 0, 225) == 5.0);
  CAM_EXPECT(b.maxOver(175.1, 175.2, 112.6, 112.7) == 5.0);   // the tall cell itself
  CAM_EXPECT(b.maxOver(0, 100, 0, 100) >= brute(h, 0, 100, 0, 100));
}
