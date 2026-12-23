// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
//
// Deterministic generator of large NC programs in the style of the shop's Fusion 360 Haas post
// (docs/hsim/fusion-sbhx-post.md), for measuring hsim on real-size programs and for a size
// regression test. Our own code, written from the docs only; NOT post output.
//
// The programs are inch (G20, G90 G94 G17), every coordinate with a decimal point, four decimals,
// sequence numbers N10 step 5, DPRNT notes, a block-deleted tool check at the start, M1 before
// every tool change but the first, multi-axis positioning moves as `G1 ... F300.`, the Z retract
// `G53 G0 Z0.` with G43 active, a lone `T<next>` preload after each G43, and four operations:
//   1. adaptive-style clearing (T2, 1/2 in flat): a helical ramp, then trochoidal loops of short
//      G1 moves row by row, level by level, in a pocket of the plate;
//   2. 3D parallel finish (T7, 1/4 in ball): zig-zag rows of tiny G1 X Y Z moves (step below
//      0.1 mm) over a smooth dome in the pocket;
//   3. spot drilling (T3, G81) and 4. peck drilling (T4, G83) of a row of holes in the border.
// They are written for the job tests/hsim/jobs/vise_fusion_large.job.json (the fixtures/hsim/fusion
// plate and vise with a ball end mill added) on fixtures/hsim/fusion/test_vmc_inch_g53.machine.json,
// where they are meant to verify clean. TEST DATA ONLY: never proof that a program is safe on a
// machine.
//
// Contract: a pure function of its options (no randomness, no clock); the same options give the
// same bytes on every platform (fixed-point formatting by integer arithmetic).
#ifndef CAM_TESTS_HSIM_LARGE_PROGRAM_H_
#define CAM_TESTS_HSIM_LARGE_PROGRAM_H_

#include <string>
#include <string_view>

namespace cam::hsim {

struct LargeProgramOptions {
  // Adaptive clearing: Z levels of 0.1 in (1..3), trochoid loop radius (in), advance of the loop
  // centre per loop (in), G1 segments per loop.
  int adaptiveLevels = 1;
  double trochoidRadius = 0.1;
  double trochoidAdvance = 0.05;
  int trochoidSegments = 16;
  // 3D parallel finish: distance between points along a row (in) and between rows (in).
  double finishStep = 0.003;
  double finishStepover = 0.25;
  double finishFeed = 100.0;  // in/min
  // Holes in the border (spot and peck drilled).
  int holes = 20;
  // Sequence numbers on every block (the post's default).
  bool sequenceNumbers = true;
};

// The options of the named size: "1k", "10k", "100k" or "300k" (about that many lines; the 1k
// program's finish steps are 1.27 mm). Unknown names give the default options (the 10k program).
LargeProgramOptions largeProgramPreset(std::string_view name);

// The program text, '\n' line ends, starting and ending with '%'.
std::string fusionStyleLargeProgram(const LargeProgramOptions& options);

}  // namespace cam::hsim

#endif  // CAM_TESTS_HSIM_LARGE_PROGRAM_H_
