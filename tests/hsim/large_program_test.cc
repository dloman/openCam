// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
//
// Size regression for hsim (docs/hsim/performance.md): a generated program of about 10,000 lines
// in the style of the shop's Fusion 360 Haas post (large_program.h; generated here, not checked
// in) runs through hsim_run, the call the web app makes, on the inch Fusion test machine with
// tests/hsim/jobs/vise_fusion_large.job.json.
//   - The generator is deterministic and writes the post's number format.
//   - The 10k program verifies: every motion simulated, no issue but interpreter notes.
//   - A small program whose ball end mill has too short flutes for the finish (a shank contact
//     on most finishing moves, so the stock is re-exported on nearly every motion) reports the
//     same shank contacts, on the same lines, as before the performance changes of 2026-12-23.
// No time bound: correctness only (the test target is size "large").
#include <cstdio>
#include <string>
#include <vector>

#include "app/core_api/web/hsim_api.h"
#include "engine/testing/cam_test.h"
#include "engine/testing/data_file.h"
#include "tests/hsim/large_program.h"

using namespace cam;
using namespace cam::hsim;

namespace {

const std::string kMachine = "fixtures/hsim/fusion/test_vmc_inch_g53.machine.json";
const std::string kJob = "tests/hsim/jobs/vise_fusion_large.job.json";

std::size_t countLines(const std::string& s) {
  std::size_t n = 0;
  for (char c : s) n += c == '\n';
  return n;
}

// Every value of an axis, centre, feed or cycle word has a decimal point (the post's format).
bool everyCoordinateHasDecimalPoint(const std::string& text, std::string& bad) {
  std::size_t start = 0;
  while (start < text.size()) {
    std::size_t end = text.find('\n', start);
    if (end == std::string::npos) end = text.size();
    const std::string line = text.substr(start, end - start);
    start = end + 1;
    if (line.empty() || line[0] == '(' || line.rfind("DPRNT", 0) == 0) continue;
    std::size_t k = 0;
    while (k < line.size()) {
      std::size_t e = line.find(' ', k);
      if (e == std::string::npos) e = line.size();
      const std::string word = line.substr(k, e - k);
      k = e + 1;
      if (word.size() < 2 || std::string("XYZIJFRQ").find(word[0]) == std::string::npos) continue;
      if (word.find('.') == std::string::npos) {
        bad = line;
        return false;
      }
    }
  }
  return true;
}

std::string run(const std::string& machine, const std::string& job, const std::string& program) {
  return hsim_run(machine.c_str(), job.c_str(), program.c_str(), 0, nullptr, nullptr);
}

// Top-level JSON member as text (number or string); "" when missing. Enough for these checks.
std::string member(const std::string& json, const std::string& name) {
  const std::string key = "\"" + name + "\":";
  const std::size_t p = json.find(key);
  if (p == std::string::npos) return "";
  std::size_t b = p + key.size(), e = b;
  if (json[b] == '"') return json.substr(b + 1, json.find('"', b + 1) - b - 1);
  while (e < json.size() && json[e] != ',' && json[e] != '}') ++e;
  return json.substr(b, e - b);
}

// The issues of a result as (kind, severity, line) in list order.
struct IssueKey {
  std::string kind, severity;
  int line;
};
std::vector<IssueKey> issues(const std::string& json) {
  std::vector<IssueKey> out;
  for (std::size_t p = json.find("{\"stage\":"); p != std::string::npos; p = json.find("{\"stage\":", p + 1)) {
    const std::string one = json.substr(p, json.find("\"message\":", p) - p);
    out.push_back({member(one, "kind"), member(one, "severity"), std::stoi(member(one, "line"))});
  }
  return out;
}

}  // namespace

CAM_TEST(LargeProgram, GeneratorIsDeterministicAndWritesThePostFormat) {
  const std::string a = fusionStyleLargeProgram(largeProgramPreset("10k"));
  const std::string b = fusionStyleLargeProgram(largeProgramPreset("10k"));
  CAM_EXPECT(a == b);
  const std::size_t n = countLines(a);
  std::printf("  10k program: %zu lines, %zu bytes\n", n, a.size());
  CAM_EXPECT(n >= 9500 && n <= 11000);
  CAM_EXPECT(a.rfind("%\n", 0) == 0);
  CAM_EXPECT(a.size() > 2 && a.substr(a.size() - 2) == "%\n");
  std::string bad;
  CAM_EXPECT(everyCoordinateHasDecimalPoint(a, bad));
  if (!bad.empty()) std::printf("  no decimal point: %s\n", bad.c_str());
  // The 3D finish moves are below 0.1 mm (0.003 in steps).
  CAM_EXPECT(largeProgramPreset("10k").finishStep * 25.4 < 0.1);
  CAM_EXPECT(largeProgramPreset("100k").finishStep * 25.4 < 0.1);
  CAM_EXPECT(largeProgramPreset("300k").finishStep * 25.4 < 0.1);
}

CAM_TEST(LargeProgram, TenThousandLineProgramVerifies) {
  const std::string machine = ::cam::testing::readDataFile(kMachine);
  const std::string job = ::cam::testing::readDataFile(kJob);
  CAM_ASSERT(!machine.empty() && !job.empty());
  const std::string program = fusionStyleLargeProgram(largeProgramPreset("10k"));
  const std::string json = run(machine, job, program);
  std::printf("  status %s, motions %s, simulated %s, JSON %zu bytes, blob %u bytes\n", member(json, "status").c_str(),
              member(json, "motionCount").c_str(), member(json, "simulatedMotions").c_str(), json.size(),
              hsim_result_data_size());
  CAM_EXPECT(member(json, "status") == "verified");
  CAM_EXPECT(member(json, "engineStatus") == "verified");
  const std::string motions = member(json, "motionCount");
  CAM_EXPECT(!motions.empty() && std::stol(motions) >= 10000);
  CAM_EXPECT(member(json, "simulatedMotions") == motions);
  for (const auto& i : issues(json)) {
    if (i.severity != "info") std::printf("  unexpected issue: %s %s line %d\n", i.kind.c_str(), i.severity.c_str(), i.line);
    CAM_EXPECT(i.severity == "info");
  }
}

CAM_TEST(LargeProgram, ShortFluteShankContactsUnchanged) {
  const std::string machine = ::cam::testing::readDataFile(kMachine);
  std::string job = ::cam::testing::readDataFile(kJob);
  CAM_ASSERT(!machine.empty() && !job.empty());
  // T7 with 0.2 in of flutes: the shank is in the stock where the finish goes below Z-0.1.
  const std::string from = "\"shape\": \"ball\", \"diameter\": 0.25, \"flute_length\": 0.75";
  const std::size_t at = job.find(from);
  CAM_ASSERT(at != std::string::npos);
  job.replace(at, from.size(), "\"shape\": \"ball\", \"diameter\": 0.25, \"flute_length\": 0.2");
  LargeProgramOptions o = largeProgramPreset("1k");
  o.finishStep = 0.4;
  o.finishStepover = 0.5;
  o.trochoidAdvance = 0.5;
  o.holes = 2;
  const std::string json = run(machine, job, fusionStyleLargeProgram(o));
  CAM_EXPECT(member(json, "status") == "issues found");
  // Recorded with the engine before the 2026-12-23 performance changes (e076b94; bench:
  // --preset 1k --finish-step 0.4 --finish-stepover 0.5 --advance 0.5 --holes 2 on the
  // short-flute job).
  const std::vector<int> expected{393, 394, 395, 396, 397, 398, 399, 400, 401, 407, 408, 409, 415};
  std::vector<int> lines;
  for (const auto& i : issues(json)) {
    if (i.severity == "info") continue;
    CAM_EXPECT(i.kind == "shank_contact" && i.severity == "error");
    lines.push_back(i.line);
  }
  CAM_EXPECT(lines == expected);
  if (lines != expected) {
    std::printf("  shank contacts on lines:");
    for (int l : lines) std::printf(" %d", l);
    std::printf("\n");
  }
}
