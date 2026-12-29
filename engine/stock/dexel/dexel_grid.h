// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
//
// Package V12: the Z-direction dexel grid of one stock snapshot (RFC 0010 section 3).
//
// Layout (the same cells as the V2 height map, so the two can be compared ray for ray)
//   A regular XY grid over the stock box with square cells of `cell` mm: origin at the box's min
//   corner, nx = max(1, ceil(dx / cell)), likewise ny. Ray (i, j) is the vertical line through
//   the cell centre origin + ((i + 0.5) cell, (j + 0.5) cell). The last row and column of rays
//   may lie just outside the box when dx is not a multiple of the cell (as in the height map).
//
// Material along a ray
//   A sorted list of disjoint segments [lo, hi] in integer micrometres (int32), lo < hi.
//   Segment ends are always rounded in the direction that keeps material (lo down, hi up), so a
//   segment holds at least the material the exact computation would leave on that ray.
//
// Tiles and sharing
//   Rays are grouped in tiles of kTileSize x kTileSize. A snapshot holds one shared, immutable
//   tile per tile position; a cut copies only the tiles it changes, so snapshots share every
//   tile they have in common (copy-on-write). A fresh box shares one tile for all its interior
//   tiles. changedTiles() lists the tile positions whose tile differs (by identity) between two
//   snapshots: the tiles whose display or collision mesh must be refreshed.
//
// Display and collision mesh (tileMesh, stockMesh)
//   Each segment is a closed box over its cell square (clipped to the stock box in XY) from lo to
//   hi. Within a tile, rays with identical segments are merged into rectangles (runs along x,
//   then equal runs along y). Each box has its own 8 vertices, so every edge is used once in each
//   direction (the CollisionWorld contract); boxes may touch but never overlap. The mesh is the
//   material the dexels hold, i.e. what each ray samples extended over its cell, like the height
//   map mesh: callers that need conservative contacts erode their bodies as V4 does.
//
// Hash (contentHash)
//   FNV-1a 64 over the layout and every ray's segments in row-major order: equal hashes on two
//   platforms mean byte-identical stock (the determinism gate).
//
// Rays run along z. A full tri-dexel model adds X and Y grids (M4) with the same tile type,
// rays along x or y; this header keeps the ray axis implicit (Z) so that change is additive.
#pragma once

#include <cstdint>
#include <memory>
#include <span>
#include <vector>

#include "engine/types/box.h"
#include "engine/types/mesh.h"
#include "engine/types/vec.h"

namespace cam::stock::dexel {

inline constexpr int kTileShift = 5;
inline constexpr int kTileSize = 1 << kTileShift;  // rays per tile side
inline constexpr int kTileRays = kTileSize * kTileSize;
inline constexpr double kUnitsPerMm = 1000.0;      // segment ends are micrometres

struct Segment {
  std::int32_t lo = 0;
  std::int32_t hi = 0;
  bool operator==(const Segment&) const = default;
};

// Immutable once shared. Rays in row-major order within the tile (local j * kTileSize + i).
struct DexelTile {
  std::vector<std::uint32_t> offsets;  // kTileRays + 1 entries into segments
  std::vector<Segment> segments;
  std::span<const Segment> ray(int local) const {
    return {segments.data() + offsets[local], segments.data() + offsets[local + 1]};
  }
  std::size_t bytes() const { return offsets.size() * sizeof(std::uint32_t) + segments.size() * sizeof(Segment); }
};

struct DexelGrid {
  Box3 box;                  // the stock box given to createBox
  Vec2 origin;               // box min corner in XY
  double cell = 0.0;
  int nx = 0, ny = 0;
  int tilesX = 0, tilesY = 0;
  double bottom = 0.0;       // box.min.z (topAt's answer for a ray with no material)
  std::vector<std::shared_ptr<const DexelTile>> tiles;  // tilesX * tilesY, row-major

  Vec2 rayXY(int i, int j) const { return origin + Vec2{(i + 0.5) * cell, (j + 0.5) * cell}; }
  int tileIndex(int i, int j) const { return (j >> kTileShift) * tilesX + (i >> kTileShift); }
  static int localIndex(int i, int j) { return (j & (kTileSize - 1)) * kTileSize + (i & (kTileSize - 1)); }
  std::span<const Segment> ray(int i, int j) const { return tiles[tileIndex(i, j)]->ray(localIndex(i, j)); }
};

inline double toMm(std::int32_t um) { return um / kUnitsPerMm; }

// Mesh of one tile (index into DexelGrid::tiles); empty mesh if the tile holds no material.
Mesh tileMesh(const DexelGrid& grid, int tile);
// All tiles in tile order, concatenated.
Mesh stockMesh(const DexelGrid& grid);
// Tile positions whose tile differs between two snapshots of the same stock (same layout).
std::vector<int> changedTiles(const DexelGrid& older, const DexelGrid& newer);
std::uint64_t contentHash(const DexelGrid& grid);
// Bytes held by the distinct tiles of the given snapshots (shared tiles counted once).
std::size_t distinctTileBytes(std::span<const DexelGrid* const> grids);
// Material volume, mm^3: sum over rays of segment lengths times the (clipped) cell area.
double materialVolume(const DexelGrid& grid);

}  // namespace cam::stock::dexel
