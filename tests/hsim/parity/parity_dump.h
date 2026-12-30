// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
//
// hsim parity baseline (RFC 0011 section 5 step 1, card C1). A canonical, byte-exact text dump of
// what hsim says today, with the Haas dialect hardcoded in the interpreter, so every later step of
// the controller-profile migration (C3-C7) can prove the Haas results did not change by one byte,
// and step C8 can prove it changed message wording only.
//
// The dump is a set of golden files (tests/hsim/parity/golden/, kGoldenFiles):
//   hsim_cases.txt     every case of tests/hsim/manifest.json (V9 faults, clean, other clean), per
//                      block delete run: setup error or the pre-run issues (V7 prerunCheck), the
//                      interpreter result (every Motion, OffsetChange and InterpEvent field, warnings,
//                      or the RefusalKind and message), the V9 runner's findings (runToday), and the
//                      V4 machine simulation result (runProgramOnMachine, fast path, dumpResult)
//   large_program.txt  the generated Fusion-style program (tests/hsim/large_program.h, preset "1k")
//                      through the same pipeline and through hsim_run
//   hsim_api.txt       hsim_run JSON (laid out one member per line) and the blob's arrays (name, type,
//                      length, FNV-1a hash of the bytes) for the fixture programs and setups, and
//                      hsim_validate_setup for every fixture machine file with every job file
//   interp.txt         the interpreter alone, per fixture machine file and block delete position
//                      (options from buildSimulationInputs, plus a fixed corpus job: D table, G54,
//                      the corpus subprogram): the haas_corpus programs, and a probe of every G code
//                      G0-G999.9, M code M0-M999 and letter A-Z alone in a block (3-axis and with an
//                      A axis added), listing every outcome that is not the generic "unsupported"
//                      refusal
// Doubles are %a (exact bits). No timing, no paths of the build machine, no hash of anything
// unordered: the dump is a pure function of the checked-in files and the code.
//
// Messages are message tokens (parity_text.h). Comparison modes:
//   kExact           byte for byte (the gate for C3-C7)
//   kIgnoreMessages  byte for byte after maskMessages() on both sides (the C8 exception: message
//                    strings may change, nothing else)
//
// How to use (also in tests/hsim/parity/BUILD.bazel):
//   bazel test //tests/hsim/parity:parity_test                       exact (the default)
//   bazel test //tests/hsim/parity:parity_ignore_messages_test       C8 mode
//   bazel run  //tests/hsim/parity:parity_update                     rewrite the golden files from the
//                                                                    working tree (founder review)
// On a difference the test reports the first differing lines per file and writes the full actual
// file to the test's undeclared outputs (bazel-testlogs/tests/hsim/parity/parity_test/test.outputs/,
// zipped unless --nozip_undeclared_test_outputs). For a whole-tree diff without touching the
// golden files: bazel run //tests/hsim/parity:parity_update -- /abs/dir, then
// diff -r tests/hsim/parity/golden /abs/dir.
#pragma once

#include <string>
#include <utility>
#include <vector>

namespace cam::hsim::parity {

inline const std::vector<std::string> kGoldenFiles = {"hsim_cases.txt", "large_program.txt", "hsim_api.txt",
                                                      "interp.txt"};

enum class CompareMode { kExact, kIgnoreMessages };

// Maps a workspace path to its contents ("" when unreadable). Must be a plain function: the V9
// manifest loader takes a function pointer.
using ReadFile = std::string (*)(const std::string& workspacePath);

// The named golden file's content as the code makes it today. Unknown names give "".
std::string makeGoldenFile(const std::string& name, ReadFile read);

// "" when `expected` and `actual` agree under `mode`; otherwise a short report.
std::string compareGolden(const std::string& expected, const std::string& actual, CompareMode mode);

}  // namespace cam::hsim::parity
