// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
//
// Test helpers for package V4: a synthetic 3-axis VMC and a vise job built in code (no files,
// so the same tests run in the WebAssembly build). Numbers copy fixtures/hsim test_vmc and
// vise_basic; holders are stepped so the fake CollisionWorld can model them. Test-only.
#pragma once

#include <string>

#include "engine/ports/collision_world.h"
#include "engine/sim/machine/machine_sim.h"
#include "engine/sim/setup/prerun_check.h"

namespace cam::sim::machine::testing {

// test_vmc machine (travel X -762..0, Y -406..0, Z -508..0, spindle nose radius 70 x 120 at the
// gauge line, tool change at machine zero) and the vise_basic job (G54 -350 -200 -400; stock
// 100 x 60 x 20; fixed jaw, moving jaw, two parallels, vise base). Tools:
//   T1 10 mm flat, flutes 22, stick-out 35, gauge 95, holder stepped r 20 (35..60 above the
//      tip... i.e. 0..25 below the gauge line r 31.75, 25..60 r 20), H1 = 95
//   T3 6.8 mm flat "drill" (flat so the fake can model it), flutes 50, gauge 115, H3 = 115
//   T5 10 mm stub, flutes 15, stick-out 20, gauge 60, holder r 16, H5 = 60
setup::Setup viseSetup();

CollisionWorldFactory fakeFactory();
CollisionWorldFactory fclFactory();   // defined in machine_sim_fcl_test.cc's library

Result<MachineSimResult> runText(const setup::Setup& setup, const std::string& program,
                                 const CollisionWorldFactory& factory, const SimOptions& options = {});

// First issue of `kind` on `line`, or nullptr.
const Issue* findIssue(const MachineSimResult& r, IssueKind kind, int line);
std::string describe(const MachineSimResult& r);

// Benchmark program (machine_benchmark, machine_result_dump): T1 facing passes over the
// vise_basic stock, feeds cutting the stock, with a retract and rapid every 50 moves.
std::string syntheticProgram(long long motions);

// Program text from lines: "%", then each line, then "%"; line numbers start at 1 with "%".
std::string program(const std::vector<std::string>& lines);

}  // namespace cam::sim::machine::testing
