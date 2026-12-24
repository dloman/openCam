// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
#include "engine/stock/dexel/dexel_grid.h"

#include <algorithm>
#include <cstring>
#include <set>

namespace cam::stock::dexel {
namespace {

struct Rect {
  int i0, i1, j0, j1;
  std::span<const Segment> segs;
};

bool sameSegs(std::span<const Segment> a, std::span<const Segment> b) {
  return a.size() == b.size() && std::equal(a.begin(), a.end(), b.begin());
}

void appendBox(Mesh& m, double x0, double x1, double y0, double y1, double z0, double z1) {
  const auto base = static_cast<std::uint32_t>(m.vertices.size());
  for (int k = 0; k < 8; ++k) m.vertices.push_back({(k & 1) ? x1 : x0, (k & 2) ? y1 : y0, (k & 4) ? z1 : z0});
  static constexpr std::uint32_t kTris[36] = {0, 2, 3, 0, 3, 1,  4, 5, 7, 4, 7, 6,  0, 1, 5, 0, 5, 4,
                                              2, 6, 7, 2, 7, 3,  0, 4, 6, 0, 6, 2,  1, 3, 7, 1, 7, 5};
  for (std::uint32_t t : kTris) m.indices.push_back(base + t);
}

double cellEdge(double origin, double cell, int k, double limit) { return std::min(origin + k * cell, limit); }

void fnv(std::uint64_t& h, const void* data, std::size_t n) {
  const auto* p = static_cast<const unsigned char*>(data);
  for (std::size_t k = 0; k < n; ++k) {
    h ^= p[k];
    h *= 1099511628211ull;
  }
}
void fnvDouble(std::uint64_t& h, double v) {
  std::uint64_t bits;
  std::memcpy(&bits, &v, sizeof bits);
  for (int k = 0; k < 8; ++k) {
    const unsigned char b = static_cast<unsigned char>(bits >> (8 * k));
    fnv(h, &b, 1);
  }
}
void fnvInt(std::uint64_t& h, std::int64_t v) {
  for (int k = 0; k < 8; ++k) {
    const unsigned char b = static_cast<unsigned char>(static_cast<std::uint64_t>(v) >> (8 * k));
    fnv(h, &b, 1);
  }
}

}  // namespace

Mesh tileMesh(const DexelGrid& g, int tile) {
  Mesh m;
  const int ti = tile % g.tilesX, tj = tile / g.tilesX;
  const int i0 = ti * kTileSize, i1 = std::min(g.nx, i0 + kTileSize);
  const int j0 = tj * kTileSize, j1 = std::min(g.ny, j0 + kTileSize);
  std::vector<Rect> done, active;
  for (int j = j0; j < j1; ++j) {
    std::vector<Rect> next;
    int i = i0;
    while (i < i1) {
      const auto segs = g.ray(i, j);
      int e = i;
      while (e + 1 < i1 && sameSegs(g.ray(e + 1, j), segs)) ++e;
      if (!segs.empty()) {
        Rect r{i, e, j, j, segs};
        for (Rect& a : active) {
          if (a.i0 == i && a.i1 == e && a.j1 == j - 1 && sameSegs(a.segs, segs)) {
            r.j0 = a.j0;
            a.i0 = -1;  // consumed
            break;
          }
        }
        next.push_back(r);
      }
      i = e + 1;
    }
    for (const Rect& a : active)
      if (a.i0 >= 0) done.push_back(a);
    active = std::move(next);
  }
  for (const Rect& a : active) done.push_back(a);
  std::sort(done.begin(), done.end(), [](const Rect& a, const Rect& b) { return a.j0 != b.j0 ? a.j0 < b.j0 : a.i0 < b.i0; });
  for (const Rect& r : done) {
    const double x0 = g.origin.x + r.i0 * g.cell, x1 = cellEdge(g.origin.x, g.cell, r.i1 + 1, g.box.max.x);
    const double y0 = g.origin.y + r.j0 * g.cell, y1 = cellEdge(g.origin.y, g.cell, r.j1 + 1, g.box.max.y);
    for (const Segment& s : r.segs) appendBox(m, x0, x1, y0, y1, toMm(s.lo), toMm(s.hi));
  }
  return m;
}

Mesh stockMesh(const DexelGrid& g) {
  Mesh all;
  for (int t = 0; t < static_cast<int>(g.tiles.size()); ++t) {
    Mesh m = tileMesh(g, t);
    const auto base = static_cast<std::uint32_t>(all.vertices.size());
    all.vertices.insert(all.vertices.end(), m.vertices.begin(), m.vertices.end());
    for (std::uint32_t k : m.indices) all.indices.push_back(base + k);
  }
  return all;
}

std::vector<int> changedTiles(const DexelGrid& older, const DexelGrid& newer) {
  std::vector<int> out;
  const std::size_t n = std::min(older.tiles.size(), newer.tiles.size());
  for (std::size_t k = 0; k < n; ++k)
    if (older.tiles[k] != newer.tiles[k]) out.push_back(static_cast<int>(k));
  return out;
}

std::uint64_t contentHash(const DexelGrid& g) {
  std::uint64_t h = 14695981039346656037ull;
  fnvInt(h, g.nx);
  fnvInt(h, g.ny);
  fnvDouble(h, g.cell);
  fnvDouble(h, g.origin.x);
  fnvDouble(h, g.origin.y);
  fnvDouble(h, g.bottom);
  for (int j = 0; j < g.ny; ++j)
    for (int i = 0; i < g.nx; ++i) {
      const auto segs = g.ray(i, j);
      fnvInt(h, static_cast<std::int64_t>(segs.size()));
      for (const Segment& s : segs) {
        fnvInt(h, s.lo);
        fnvInt(h, s.hi);
      }
    }
  return h;
}

std::size_t distinctTileBytes(std::span<const DexelGrid* const> grids) {
  std::set<const DexelTile*> seen;
  std::size_t bytes = 0;
  for (const DexelGrid* g : grids)
    for (const auto& t : g->tiles)
      if (seen.insert(t.get()).second) bytes += t->bytes();
  return bytes;
}

double materialVolume(const DexelGrid& g) {
  double v = 0.0;
  for (int j = 0; j < g.ny; ++j) {
    const double y0 = g.origin.y + j * g.cell, y1 = cellEdge(g.origin.y, g.cell, j + 1, g.box.max.y);
    for (int i = 0; i < g.nx; ++i) {
      const double x0 = g.origin.x + i * g.cell, x1 = cellEdge(g.origin.x, g.cell, i + 1, g.box.max.x);
      std::int64_t len = 0;
      for (const Segment& s : g.ray(i, j)) len += static_cast<std::int64_t>(s.hi) - s.lo;
      v += (x1 - x0) * (y1 - y0) * (static_cast<double>(len) / kUnitsPerMm);
    }
  }
  return v;
}

}  // namespace cam::stock::dexel
