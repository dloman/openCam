// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
#include "engine/sim/machine/height_bound.h"

#include <algorithm>
#include <limits>

namespace cam::sim::machine {

HeightBound::HeightBound(const HeightGrid& g) {
  if (g.nx <= 0 || g.ny <= 0 || g.h.size() != static_cast<std::size_t>(g.nx) * g.ny ||
      g.xs.size() != static_cast<std::size_t>(g.nx) + 1 || g.ys.size() != static_cast<std::size_t>(g.ny) + 1)
    return;  // not valid(): callers fall back to the exact check
  xs_ = g.xs;
  ys_ = g.ys;
  Level base;
  base.nx = g.nx;
  base.ny = g.ny;
  base.m = g.h;
  levels_.push_back(std::move(base));
  for (int l = 1; l <= 3; ++l) {
    const Level& fine = levels_.back();
    Level c;
    c.shift = 3 * l;
    c.nx = (fine.nx + 7) / 8;
    c.ny = (fine.ny + 7) / 8;
    c.m.assign(static_cast<std::size_t>(c.nx) * c.ny, -std::numeric_limits<double>::infinity());
    for (int j = 0; j < fine.ny; ++j)
      for (int i = 0; i < fine.nx; ++i) {
        double& t = c.m[static_cast<std::size_t>(j / 8) * c.nx + i / 8];
        t = std::max(t, fine.m[static_cast<std::size_t>(j) * fine.nx + i]);
      }
    levels_.push_back(std::move(c));
  }
}

double HeightBound::maxOver(double x0, double x1, double y0, double y1) const {
  constexpr double kNone = -std::numeric_limits<double>::infinity();
  // Anything malformed (no grid, NaN, reversed bounds) answers +infinity: "may be close".
  if (!valid() || !(x0 <= x1) || !(y0 <= y1)) return std::numeric_limits<double>::infinity();
  const int nx = levels_[0].nx, ny = levels_[0].ny;
  // Cell i meets [x0, x1] iff xs[i] <= x1 and xs[i + 1] >= x0.
  auto range = [](const std::vector<double>& b, int n, double lo, double hi, int& a, int& z) {
    // first i with b[i + 1] >= lo; last i with b[i] <= hi
    a = static_cast<int>(std::lower_bound(b.begin() + 1, b.end(), lo) - (b.begin() + 1));
    z = static_cast<int>(std::upper_bound(b.begin(), b.end() - 1, hi) - b.begin()) - 1;
    a = std::max(a, 0);
    z = std::min(z, n - 1);
  };
  int i0, i1, j0, j1;
  range(xs_, nx, x0, x1, i0, i1);
  range(ys_, ny, y0, y1, j0, j1);
  if (i0 > i1 || j0 > j1) return kNone;
  for (const Level& l : levels_) {
    const int ti0 = i0 >> l.shift, ti1 = i1 >> l.shift, tj0 = j0 >> l.shift, tj1 = j1 >> l.shift;
    const long long count = static_cast<long long>(ti1 - ti0 + 1) * (tj1 - tj0 + 1);
    if (count > kMaxTiles && &l != &levels_.back()) continue;
    double best = kNone;
    for (int tj = tj0; tj <= tj1; ++tj)
      for (int ti = ti0; ti <= ti1; ++ti) best = std::max(best, l.m[static_cast<std::size_t>(tj) * l.nx + ti]);
    return best;
  }
  return kNone;  // unreachable: the last level always answers
}

}  // namespace cam::sim::machine
