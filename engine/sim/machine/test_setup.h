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
#include "engine/sim/machine/rotary_motion.h"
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

// Synthetic table-table B/C machine for the rotary tests (card V11; invented numbers in the
// spirit of the InfiMaker K1, not its geometry; built in code so the wasm tests run it too).
//   base; saddle: Y (table side, axis -Y, -100..100); trunnion: B about +Y through the origin,
//   -30..110 deg, 2000 deg/min rapid; platter: C about +Z through the origin, continuous,
//   3600 deg/min rapid; the workpiece link. Tool side: carriage X (+X, -150..150), head Z (+Z,
//   0..200). Linear rapid rates 10000 mm/min. Spindle gauge point (0, 0, 150) at home, tool
//   direction -Z: at Z0 the gauge line is 150 mm above the platter face (z = 0, on the B axis).
//   Bodies: "platter" cylinder r 60, z -20..0 (platter link); "cradle" box x -70..70,
//   y -70..70, z -70..-40 (trunnion link); "nose" cylinder r 30, z 150..230, and "head" box
//   x -60..60, y -60..60, z 230..400 (head link).
MachineDefinition tableTableMachine();
// Its model input: part zero at the platter centre (identity); fixture "vise" box x -30..30,
// y -20..20, z 0..40; with `stock`, a stock box x -15..15, y -10..10, z 40..55; with `tool`,
// rotaryTestTool() in the spindle. Extra fixtures are appended by the tests.
RotaryModelInput tableTableInput(const MachineDefinition& machine, bool tool, bool stock);
// 10 mm flat end mill, flutes 20, stick-out 30, gauge length 80, holder r 16 (0..50 above the
// holder's nose).
ToolAssembly rotaryTestTool();
// Box fixture in part coordinates.
setup::FixtureSpec boxFixture(const char* name, Vec3 lo, Vec3 hi);

// NC replay on the table-table machine (card V13). tableTableSetup(): tableTableMachine() with
// Z travel -200..200 (so the tool reaches the B axis) and the tool-change position (0, 0, 200);
// the job: G54 (0, 0, -150) (part zero at the platter centre, so program X/Y/Z are the tool
// tip's machine-frame coordinates at Y0), T1 rotaryTestTool() with H1 = 80, D1 = 10, fixture
// "vise" box x -15..15, y -15..15, z 0..40, stock box x -25..25, y -25..25, z 40..60.
setup::Setup tableTableSetup();
// Options for it, all set: B not continuous, C shortest path, both joint-linear; rapid path
// synchronized; G94 rotary feed combined deg/mm (interpreter); work offsets measured at B0 C0;
// start at X0 Y0 Z200 B0 C0; M06 moves only Z.
struct RotaryRunOptions {
  InterpOptions interp;   // only the rotary fields are used (the rest comes from the setup)
  SimOptions sim;
};
RotaryRunOptions rotaryRunOptions();
// Interprets `program` with the setup's interpreter options plus options.interp's rotary
// fields and simulates it (no pre-run check). An interpreter error is a kCannotVerify issue
// with the interpreter's message, as in runProgramOnMachine.
Result<MachineSimResult> runRotaryText(const setup::Setup& setup, const std::string& program,
                                       const CollisionWorldFactory& factory, const RotaryRunOptions& options);

// Program text from lines: "%", then each line, then "%"; line numbers start at 1 with "%".
std::string program(const std::vector<std::string>& lines);

}  // namespace cam::sim::machine::testing
