// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
// Dexel stock timing and memory (package V12). Not a test; prints wall-clock times.
//   bazel run -c opt //engine/stock/dexel:dexel_benchmark [-- moves]
// Stock: a 120 mm cube at 0.2 mm (600 x 600 rays). Programs of `moves` (default 100000) short
// moves (1 mm):
//   vertical-flat  port remove(), 6 mm flat end, zigzag layers 1 mm deep, 3 mm stepover;
//   tilted-ball    cutPosed(), 6 mm ball, axis tilted up to 25 deg and changing every move;
//   tilted-bull    cutPosed(), 8 mm bull r1, same motion;
//   per-move       cutPosed() called once per move (how a simulator stepping motions calls it),
//                  tilted ball, 10 % of the moves.
// Memory: bytes of the distinct tiles of the final snapshot, and of the first and final
// snapshots together (sharing), plus peak RSS where the platform reports it.
//
// Recorded 2026-12-23 (Apple arm64 laptop; -c opt; wasm under Node.js 20; same hashes in both):
//                   native          wasm
//   vertical-flat   4.1-4.7 s       8.5 s     (41-47 / 85 us per move)
//   tilted-ball     7.4 s           13.0 s    (74 / 130 us per move)
//   tilted-bull     47.7 s          81.0 s    (477 / 810 us per move; corner polyline, 8 chords)
//   per-move        58 us/move      142 us/move
//   memory: final snapshot 4.16 MB of tiles, first + final 4.53 MB (sharing); native peak RSS
//   58-68 MB for the whole process (move lists included).
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <vector>

#if defined(__unix__) || defined(__APPLE__)
#include <sys/resource.h>
#endif

#include "engine/stock/dexel/dexel_stock.h"

using namespace cam;
using namespace cam::stock::dexel;

namespace {

double peakRssMb() {
#if defined(__APPLE__)
  rusage u{};
  getrusage(RUSAGE_SELF, &u);
  return u.ru_maxrss / (1024.0 * 1024.0);  // bytes on macOS
#elif defined(__unix__)
  rusage u{};
  getrusage(RUSAGE_SELF, &u);
  return u.ru_maxrss / 1024.0;  // kilobytes on Linux
#else
  return 0.0;
#endif
}

ToolAssembly makeTool(CutterShape s, double d, double corner) {
  ToolAssembly t;
  t.cutter.shape = s;
  t.cutter.diameter = d;
  t.cutter.cornerRadius = corner;
  t.cutter.fluteLength = 25.0;
  return t;
}

// Zigzag layers over the cube top: 1 mm moves, 3 mm stepover, 1 mm per layer.
std::vector<Vec3> zigzagPoints(long moves) {
  std::vector<Vec3> pts;
  pts.reserve(moves + 1);
  double z = -1.0;
  pts.push_back({2.0, 2.0, z});
  while (static_cast<long>(pts.size()) <= moves) {
    for (double y = 2.0; y <= 118.0 && static_cast<long>(pts.size()) <= moves; y += 3.0) {
      const bool fwd = static_cast<int>((y - 2.0) / 3.0) % 2 == 0;
      pts.push_back({fwd ? 2.0 : 118.0, y, z});
      for (int k = 1; k <= 116 && static_cast<long>(pts.size()) <= moves; ++k)
        pts.push_back({fwd ? 2.0 + k : 118.0 - k, y, z});
    }
    z -= 1.0;
  }
  return pts;
}

void report(const char* name, long moves, double seconds, const DexelStock& s, SnapshotId first, SnapshotId last) {
  auto g0 = s.snapshotGrid(first).value();
  auto g1 = s.snapshotGrid(last).value();
  const std::vector<const DexelGrid*> one{g1.get()};
  const std::vector<const DexelGrid*> both{g0.get(), g1.get()};
  std::printf("%-14s %7ld moves  %8.2f s  %7.2f us/move  final %6.2f MB  first+final %6.2f MB  hash %016llx\n", name,
              moves, seconds, 1e6 * seconds / moves, distinctTileBytes(one) / 1048576.0,
              distinctTileBytes(both) / 1048576.0, static_cast<unsigned long long>(contentHash(*g1)));
}

}  // namespace

int main(int argc, char** argv) {
  const long moves = argc > 1 ? std::atol(argv[1]) : 100000;
  const Box3 cube{{0, 0, -120}, {120, 120, 0}};
  const auto pts = zigzagPoints(moves);
  using clock = std::chrono::steady_clock;

  {
    DexelStock s(0.2);
    const SnapshotId base = s.createBox(cube).value();
    Toolpath tp;
    tp.start = pts.front() + Vec3{0, 0, 5};
    tp.moves.push_back(LinearMove{pts.front(), 300.0, MoveType::kPlunge});
    for (std::size_t k = 1; k < pts.size(); ++k) tp.moves.push_back(LinearMove{pts[k], 1000.0, MoveType::kCutting});
    const auto t0 = clock::now();
    auto r = s.remove(base, tp, makeTool(CutterShape::kFlat, 6, 0));
    const double sec = std::chrono::duration<double>(clock::now() - t0).count();
    report("vertical-flat", moves, sec, s, base, r.value().snapshot);
  }

  auto posed = [&](const ToolAssembly& tool, long count) {
    std::vector<PosedMove> mv;
    mv.reserve(count);
    for (long k = 0; k < count; ++k) {
      const double u = 0.0007 * k;
      const Vec3 a = normalized(Vec3{0.4 * std::sin(u), 0.4 * std::cos(1.3 * u), 1.0});  // benchmark input only
      mv.push_back({pts[k], pts[k + 1], a, false, static_cast<std::size_t>(k)});
    }
    return mv;
  };
  for (int which = 0; which < 2; ++which) {
    DexelStock s(0.2);
    const SnapshotId base = s.createBox(cube).value();
    const auto tool = which == 0 ? makeTool(CutterShape::kBall, 6, 0) : makeTool(CutterShape::kBull, 8, 1);
    const auto mv = posed(tool, moves);
    const auto t0 = clock::now();
    auto r = s.cutPosed(base, mv, tool);
    const double sec = std::chrono::duration<double>(clock::now() - t0).count();
    report(which == 0 ? "tilted-ball" : "tilted-bull", moves, sec, s, base, r.value().snapshot);
  }
  {
    DexelStock s(0.2);
    const SnapshotId base = s.createBox(cube).value();
    const auto tool = makeTool(CutterShape::kBall, 6, 0);
    const long count = moves / 10;
    const auto mv = posed(tool, count);
    SnapshotId id = base;
    const auto t0 = clock::now();
    for (long k = 0; k < count; ++k) {
      const SnapshotId next = s.cutPosed(id, std::span<const PosedMove>(&mv[k], 1), tool).value().snapshot;
      if (!(id == base)) (void)s.release(id);
      id = next;
    }
    const double sec = std::chrono::duration<double>(clock::now() - t0).count();
    report("per-move", count, sec, s, base, id);
  }
  std::printf("peak RSS %.1f MB\n", peakRssMb());
  return 0;
}
