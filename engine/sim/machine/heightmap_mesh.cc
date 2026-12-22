// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
#include "engine/sim/machine/heightmap_mesh.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>

namespace cam::sim::machine {
namespace {

// Around a grid corner, quadrants in counter-clockwise order seen from +z, and the half-lines
// (cell edges leaving the corner) between consecutive quadrants: half-line k lies between
// quadrant k and quadrant k + 1.
//   quadrants: 0 SW, 1 SE, 2 NE, 3 NW        half-lines: 0 S, 1 E, 2 N, 3 W
constexpr int kQuadDi[4] = {-1, 0, 0, -1};
constexpr int kQuadDj[4] = {-1, -1, 0, 0};
constexpr double kQuadDir[4][2] = {{-1, -1}, {1, -1}, {1, 1}, {-1, 1}};
constexpr double kHalfDir[4][2] = {{0, -1}, {1, 0}, {0, 1}, {-1, 0}};

// Face-corner slots at one vertex: tops of quadrants 0..3, bottoms 4..7, walls on half-lines 8..11.
constexpr int kTop = 0, kBottom = 4, kWall = 8, kSlots = 12;

struct UnionFind {
  std::array<int, kSlots> p;
  UnionFind() { for (int i = 0; i < kSlots; ++i) p[i] = i; }
  int find(int x) { while (p[x] != x) x = p[x] = p[p[x]]; return x; }
  void unite(int a, int b) { a = find(a); b = find(b); if (a != b) p[std::max(a, b)] = std::min(a, b); }
};

struct VertexClasses {
  std::array<int, kSlots> cls;   // class per slot, -1 if the slot's face is absent
  int count = 0;
  std::array<std::array<double, 2>, kSlots> dir{};  // summed directions per class
};

class Builder {
 public:
  Builder(const HeightGrid& g, double offset) : g_(g), offset_(offset) {
    base_.assign(static_cast<std::size_t>(g.nx + 1) * (g.ny + 1), {-1, -1, -1, -1, -1});
  }

  Result<Mesh> run() {
    bool any = false;
    for (int j = 0; j < g_.ny && !any; ++j)
      for (int i = 0; i < g_.nx && !any; ++i) any = !g_.empty(i, j);
    if (!any) return makeError(ErrorCode::kNotFound, "stock mesh: no material left");
    rectangles(false);
    rectangles(true);
    walls();
    return std::move(mesh_);
  }

 private:
  // Effective column top: bottom for empty cells and outside the grid.
  double heff(int i, int j) const {
    if (i < 0 || j < 0 || i >= g_.nx || j >= g_.ny || g_.empty(i, j)) return g_.bottom;
    return g_.at(i, j);
  }
  double quadH(int ci, int cj, int q) const { return heff(ci + kQuadDi[q], cj + kQuadDj[q]); }

  // Sorted distinct heights used at a corner: bottom plus the tops of its non-empty cells.
  int cornerHeights(int ci, int cj, std::array<double, 5>& hs) const {
    int n = 0;
    hs[n++] = g_.bottom;
    for (int q = 0; q < 4; ++q) {
      const double h = quadH(ci, cj, q);
      if (h > g_.bottom) hs[n++] = h;
    }
    std::sort(hs.begin(), hs.begin() + n);
    return static_cast<int>(std::unique(hs.begin(), hs.begin() + n) - hs.begin());
  }

  VertexClasses classes(int ci, int cj, double z) const {
    std::array<double, 4> h;
    for (int q = 0; q < 4; ++q) h[q] = quadH(ci, cj, q);
    std::array<bool, 4> lower, upper;
    for (int q = 0; q < 4; ++q) {
      lower[q] = z > g_.bottom && z <= h[q];
      upper[q] = z < h[q];
    }
    std::array<bool, kSlots> present{};
    for (int q = 0; q < 4; ++q) {
      present[kTop + q] = lower[q] && !upper[q];
      present[kBottom + q] = !lower[q] && upper[q];
    }
    for (int k = 0; k < 4; ++k) {
      const int a = k, b = (k + 1) % 4;
      present[kWall + k] = upper[a] != upper[b] || lower[a] != lower[b];
    }
    UnionFind uf;
    // Horizontal edges at height z along each half-line: exactly two distinct faces meet there
    // (four is impossible for columns), or the wall runs straight through.
    for (int k = 0; k < 4; ++k) {
      const int a = k, b = (k + 1) % 4;
      std::array<int, 3> faces{};
      int n = 0;
      if (lower[a] != upper[a]) faces[n++] = lower[a] ? kTop + a : kBottom + a;
      if (lower[b] != upper[b]) faces[n++] = lower[b] ? kTop + b : kBottom + b;
      const bool wallUp = upper[a] != upper[b], wallLow = lower[a] != lower[b];
      if (wallUp != wallLow) faces[n++] = kWall + k;  // the wall ends at z
      if (n == 2) uf.unite(faces[0], faces[1]);
    }
    // Vertical edges above and below z at the corner.
    auto vertical = [&uf](const std::array<bool, 4>& s) {
      std::array<int, 4> walls{};
      int n = 0;
      for (int k = 0; k < 4; ++k)
        if (s[k] != s[(k + 1) % 4]) walls[n++] = kWall + k;
      if (n == 2) {
        uf.unite(walls[0], walls[1]);
      } else if (n == 4) {
        // Diagonal: keep the two material wedges apart. Quadrant q touches half-lines q-1 and q.
        for (int q = 0; q < 4; ++q)
          if (s[q]) uf.unite(kWall + (q + 3) % 4, kWall + q);
      }
    };
    vertical(upper);
    vertical(lower);

    VertexClasses vc;
    vc.cls.fill(-1);
    std::array<int, kSlots> rootClass;
    rootClass.fill(-1);
    for (int s = 0; s < kSlots; ++s) {
      if (!present[s]) continue;
      const int r = uf.find(s);
      if (rootClass[r] < 0) rootClass[r] = vc.count++;
      vc.cls[s] = rootClass[r];
      const double* d = s < kWall ? kQuadDir[s % 4] : kHalfDir[s - kWall];
      vc.dir[vc.cls[s]][0] += d[0];
      vc.dir[vc.cls[s]][1] += d[1];
    }
    return vc;
  }

  std::uint32_t vertex(int ci, int cj, double z, int slot) {
    std::array<double, 5> hs;
    const int n = cornerHeights(ci, cj, hs);
    int zi = -1;
    for (int k = 0; k < n; ++k)
      if (hs[k] == z) zi = k;
    // Every caller asks for a height of this corner; anything else is a bug.
    if (zi < 0) zi = 0;
    const VertexClasses vc = classes(ci, cj, z);
    const int cls = vc.cls[slot] < 0 ? 0 : vc.cls[slot];
    auto& base = base_[static_cast<std::size_t>(cj) * (g_.nx + 1) + ci][static_cast<std::size_t>(zi)];
    if (base < 0) {
      base = static_cast<std::int64_t>(mesh_.vertices.size());
      const double x = g_.xs[static_cast<std::size_t>(ci)], y = g_.ys[static_cast<std::size_t>(cj)];
      for (int c = 0; c < std::max(1, vc.count); ++c) {
        Vec3 p{x, y, z};
        if (vc.count > 1) {
          double dx = vc.dir[c][0], dy = vc.dir[c][1];
          double len = std::hypot(dx, dy);
          if (len < 0.5) {  // opposite directions cancelled: any distinct offset keeps the mesh valid
            const double a = kPiQuarter * (2 * c + 1);
            dx = std::cos(a);
            dy = std::sin(a);
            len = 1.0;
          }
          p.x += offset_ * dx / len;
          p.y += offset_ * dy / len;
        }
        mesh_.vertices.push_back(p);
      }
    }
    return static_cast<std::uint32_t>(base + cls);
  }

  void tri(std::uint32_t a, std::uint32_t b, std::uint32_t c, Vec3 na, Vec3 nb, Vec3 nc, Vec3 outward) {
    // Orientation decided on the nominal (unsplit) positions.
    if (dot(cross(nb - na, nc - na), outward) < 0) std::swap(b, c);
    mesh_.indices.insert(mesh_.indices.end(), {a, b, c});
  }

  Vec3 nominal(int ci, int cj, double z) const {
    return {g_.xs[static_cast<std::size_t>(ci)], g_.ys[static_cast<std::size_t>(cj)], z};
  }

  // Merged tops (bottomFaces = false: equal heights) or bottoms (any non-empty cell).
  void rectangles(bool bottomFaces) {
    std::vector<char> used(static_cast<std::size_t>(g_.nx) * g_.ny, 0);
    auto idx = [this](int i, int j) { return static_cast<std::size_t>(j) * g_.nx + i; };
    for (int j0 = 0; j0 < g_.ny; ++j0)
      for (int i0 = 0; i0 < g_.nx; ++i0) {
        if (used[idx(i0, j0)] || g_.empty(i0, j0)) continue;
        const double h = g_.at(i0, j0);
        auto same = [&](int i, int j) {
          return !used[idx(i, j)] && !g_.empty(i, j) && (bottomFaces || g_.at(i, j) == h);
        };
        int i1 = i0;
        while (i1 + 1 < g_.nx && same(i1 + 1, j0)) ++i1;
        int j1 = j0;
        for (;;) {
          if (j1 + 1 >= g_.ny) break;
          bool ok = true;
          for (int i = i0; i <= i1 && ok; ++i) ok = same(i, j1 + 1);
          if (!ok) break;
          ++j1;
        }
        for (int j = j0; j <= j1; ++j)
          for (int i = i0; i <= i1; ++i) used[idx(i, j)] = 1;
        face(i0, j0, i1, j1, bottomFaces ? g_.bottom : h, bottomFaces);
      }
  }

  void face(int i0, int j0, int i1, int j1, double z, bool bottomFace) {
    // Perimeter corners counter-clockwise seen from +z.
    std::vector<std::pair<int, int>> ring;
    for (int ci = i0; ci <= i1 + 1; ++ci) ring.push_back({ci, j0});
    for (int cj = j0 + 1; cj <= j1 + 1; ++cj) ring.push_back({i1 + 1, cj});
    for (int ci = i1; ci >= i0; --ci) ring.push_back({ci, j1 + 1});
    for (int cj = j1; cj >= j0 + 1; --cj) ring.push_back({i0, cj});
    std::vector<std::uint32_t> v;
    std::vector<Vec3> nom;
    for (const auto& [ci, cj] : ring) {
      int q = 0;
      for (; q < 4; ++q) {
        const int i = ci + kQuadDi[q], j = cj + kQuadDj[q];
        if (i >= i0 && i <= i1 && j >= j0 && j <= j1) break;
      }
      v.push_back(vertex(ci, cj, z, (bottomFace ? kBottom : kTop) + q));
      nom.push_back(nominal(ci, cj, z));
    }
    const Vec3 out{0, 0, bottomFace ? -1.0 : 1.0};
    if (v.size() == 4) {
      tri(v[0], v[1], v[2], nom[0], nom[1], nom[2], out);
      tri(v[0], v[2], v[3], nom[0], nom[2], nom[3], out);
      return;
    }
    const Vec3 c{0.5 * (g_.xs[static_cast<std::size_t>(i0)] + g_.xs[static_cast<std::size_t>(i1 + 1)]),
                 0.5 * (g_.ys[static_cast<std::size_t>(j0)] + g_.ys[static_cast<std::size_t>(j1 + 1)]), z};
    const auto ci = static_cast<std::uint32_t>(mesh_.vertices.size());
    mesh_.vertices.push_back(c);
    for (std::size_t k = 0; k < v.size(); ++k) {
      const std::size_t n = (k + 1) % v.size();
      tri(ci, v[k], v[n], c, nom[k], nom[n], out);
    }
  }

  // Wall on the cell edge from corner P to corner Q between heights lo and hi. slotP / slotQ:
  // wall slot of this edge at each end; outward: from the taller cell toward the lower one.
  void wall(int pi, int pj, int slotP, int qi, int qj, int slotQ, double lo, double hi, Vec3 outward) {
    auto chain = [&](int ci, int cj) {
      std::array<double, 5> hs;
      const int n = cornerHeights(ci, cj, hs);
      std::vector<double> c;
      for (int k = 0; k < n; ++k)
        if (hs[k] >= lo && hs[k] <= hi) c.push_back(hs[k]);
      return c;
    };
    const std::vector<double> l = chain(pi, pj), r = chain(qi, qj);
    std::size_t i = 0, j = 0;
    while (i + 1 < l.size() || j + 1 < r.size()) {
      const bool advanceL = j + 1 >= r.size() || (i + 1 < l.size() && l[i + 1] <= r[j + 1]);
      const std::uint32_t a = vertex(pi, pj, l[i], slotP), b = vertex(qi, qj, r[j], slotQ);
      const Vec3 na = nominal(pi, pj, l[i]), nb = nominal(qi, qj, r[j]);
      if (advanceL) {
        tri(a, b, vertex(pi, pj, l[i + 1], slotP), na, nb, nominal(pi, pj, l[i + 1]), outward);
        ++i;
      } else {
        tri(a, b, vertex(qi, qj, r[j + 1], slotQ), na, nb, nominal(qi, qj, r[j + 1]), outward);
        ++j;
      }
    }
  }

  void walls() {
    // Edges along y (x = xs[ci]) between cells (ci-1, cj) and (ci, cj): from P = (ci, cj) going
    // north (half-line N = 2 at P) to Q = (ci, cj + 1) (half-line S = 0 at Q).
    for (int ci = 0; ci <= g_.nx; ++ci)
      for (int cj = 0; cj < g_.ny; ++cj) {
        const double hl = heff(ci - 1, cj), hr = heff(ci, cj);
        if (hl == hr) continue;
        wall(ci, cj, kWall + 2, ci, cj + 1, kWall + 0, std::min(hl, hr), std::max(hl, hr),
             Vec3{hl > hr ? 1.0 : -1.0, 0, 0});
      }
    // Edges along x (y = ys[cj]) between cells (ci, cj-1) and (ci, cj): from P = (ci, cj) going
    // east (half-line E = 1 at P) to Q = (ci + 1, cj) (half-line W = 3 at Q).
    for (int cj = 0; cj <= g_.ny; ++cj)
      for (int ci = 0; ci < g_.nx; ++ci) {
        const double hb = heff(ci, cj - 1), ha = heff(ci, cj);
        if (hb == ha) continue;
        wall(ci, cj, kWall + 1, ci + 1, cj, kWall + 3, std::min(hb, ha), std::max(hb, ha),
             Vec3{0, hb > ha ? 1.0 : -1.0, 0});
      }
  }

  static constexpr double kPiQuarter = 0.78539816339744830962;
  const HeightGrid& g_;
  double offset_;
  Mesh mesh_;
  std::vector<std::array<std::int64_t, 5>> base_;  // first vertex per (corner, height index)
};

}  // namespace

Result<HeightGrid> readHeightGrid(const stock::HeightMapStock& stock, SnapshotId snapshot, const Box3& box) {
  if (box.empty() || !(box.size().x > 0) || !(box.size().y > 0) || !(box.size().z > 0))
    return makeError(ErrorCode::kInvalidArgument, "stock mesh: empty stock box");
  const double cell = stock.resolution();
  HeightGrid g;
  g.nx = std::max(1, static_cast<int>(std::ceil(box.size().x / cell)));
  g.ny = std::max(1, static_cast<int>(std::ceil(box.size().y / cell)));
  g.bottom = box.min.z;
  g.top = box.max.z;
  // Probe the layout: the last cell must exist and the next one must not.
  const Vec2 last{box.min.x + (g.nx - 0.5) * cell, box.min.y + (g.ny - 0.5) * cell};
  if (!stock.topAt(snapshot, last).ok() || stock.topAt(snapshot, last + Vec2{cell, 0}).ok() ||
      stock.topAt(snapshot, last + Vec2{0, cell}).ok() ||
      stock.topAt(snapshot, Vec2{box.min.x - 0.5 * cell, box.min.y + 0.5 * cell}).ok())
    return makeError(ErrorCode::kInternal, "stock mesh: height map cell layout is not the one this exporter reads");
  // Heights straight from the snapshot's grid (the same values topAt() returns at each cell
  // centre), after checking it has the layout probed above.
  auto view = stock.snapshotGrid(snapshot);
  if (!view.ok()) return view.error();
  const stock::HeightMapStock::Grid& sg = *view.value();
  if (sg.nx != g.nx || sg.ny != g.ny || sg.cell != cell || sg.origin.x != box.min.x || sg.origin.y != box.min.y ||
      sg.h.size() != static_cast<std::size_t>(g.nx) * g.ny)
    return makeError(ErrorCode::kInternal, "stock mesh: height map grid is not the one this exporter reads");
  g.h = sg.h;
  auto lines = [](double lo, double hi, int n, double c) {
    std::vector<double> v(static_cast<std::size_t>(n) + 1);
    for (int k = 0; k <= n; ++k) v[static_cast<std::size_t>(k)] = std::min(lo + k * c, hi);
    v.back() = hi;
    return v;
  };
  g.xs = lines(box.min.x, box.max.x, g.nx, cell);
  g.ys = lines(box.min.y, box.max.y, g.ny, cell);
  // A last column thinner than 1e-9 mm (box size an exact multiple of the cell) is dropped.
  if (g.nx > 1 && g.xs[static_cast<std::size_t>(g.nx)] - g.xs[static_cast<std::size_t>(g.nx - 1)] < 1e-9) {
    std::vector<double> h;
    for (int j = 0; j < g.ny; ++j)
      for (int i = 0; i < g.nx - 1; ++i) h.push_back(g.at(i, j));
    g.h = std::move(h);
    --g.nx;
    g.xs.pop_back();
    g.xs.back() = box.max.x;
  }
  if (g.ny > 1 && g.ys[static_cast<std::size_t>(g.ny)] - g.ys[static_cast<std::size_t>(g.ny - 1)] < 1e-9) {
    g.h.resize(static_cast<std::size_t>(g.nx) * (g.ny - 1));
    --g.ny;
    g.ys.pop_back();
    g.ys.back() = box.max.y;
  }
  return g;
}

double materialVolume(const HeightGrid& g) {
  double v = 0.0;
  for (int j = 0; j < g.ny; ++j)
    for (int i = 0; i < g.nx; ++i) {
      if (g.empty(i, j)) continue;
      const double area = (g.xs[static_cast<std::size_t>(i) + 1] - g.xs[static_cast<std::size_t>(i)]) *
                          (g.ys[static_cast<std::size_t>(j) + 1] - g.ys[static_cast<std::size_t>(j)]);
      v += (g.at(i, j) - g.bottom) * area;
    }
  return v;
}

Result<Mesh> heightGridMesh(const HeightGrid& grid, double splitOffset) {
  if (grid.nx <= 0 || grid.ny <= 0 || grid.h.size() != static_cast<std::size_t>(grid.nx) * grid.ny ||
      grid.xs.size() != static_cast<std::size_t>(grid.nx) + 1 || grid.ys.size() != static_cast<std::size_t>(grid.ny) + 1)
    return makeError(ErrorCode::kInvalidArgument, "stock mesh: inconsistent height grid");
  if (!(splitOffset > 0)) return makeError(ErrorCode::kInvalidArgument, "stock mesh: split offset must be > 0");
  Builder b(grid, splitOffset);
  return b.run();
}

}  // namespace cam::sim::machine
