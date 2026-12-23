// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
//
// Measures hsim on a large program through the C API the web app calls (hsim_run, the same
// pipeline as the WebAssembly build). Manual tool: it measures, it does not gate. Wall-clock times
// and peak memory are printed for people; nothing here feeds a result.
//
//   bazel run -c opt //tests/hsim:large_program_bench -- --preset 100k
//   bazel run -c opt //tests/hsim:large_program_bench -- --preset 10k --write /tmp/p.nc --no-run
//   bazel run -c opt //tests/hsim:large_program_bench -- --file /abs/prog.nc --either
//
// Options: --preset 10k|100k|300k (generated, tests/hsim/large_program.h), --file PATH (a program
// instead), --write PATH (save the program), --no-run, --either (machine file with block delete
// "either", as in the shop's file: both switch positions are checked), --machine PATH, --job PATH
// (defaults: the inch Fusion test machine and tests/hsim/jobs/vise_fusion_large.job.json, paths
// relative to the workspace), --issues N (print the first N issues), --json PATH (save the result
// JSON), --finish-step IN, --finish-stepover IN, --advance IN, --holes N, --finish-feed IPM (change the
// preset).
#include <sys/resource.h>

#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <sstream>
#include <string>

#include "app/core_api/web/hsim_api.h"
#include "tests/hsim/large_program.h"

namespace {

using Clock = std::chrono::steady_clock;

std::string readFile(const std::string& path) {
  std::ifstream in(path, std::ios::binary);
  if (!in) {
    std::fprintf(stderr, "cannot read %s\n", path.c_str());
    std::exit(2);
  }
  std::ostringstream s;
  s << in.rdbuf();
  return s.str();
}

long peakRssKiB() {
  rusage u{};
  getrusage(RUSAGE_SELF, &u);
#ifdef __APPLE__
  return u.ru_maxrss / 1024;  // bytes on macOS
#else
  return u.ru_maxrss;  // KiB on Linux
#endif
}

// Stage timing from the progress callback (stage numbers of hsim_set_progress).
Clock::time_point gStageStart;
int gStage = 0;
double gStageMs[8] = {};
long gStagePeakKiB[8] = {};
void onProgress(int32_t stage, double) {
  const auto now = Clock::now();
  if (stage != gStage) {
    if (gStage > 0 && gStage < 8) {
      gStageMs[gStage] += std::chrono::duration<double, std::milli>(now - gStageStart).count();
      gStagePeakKiB[gStage] = peakRssKiB();
    }
    gStage = stage;
    gStageStart = now;
  }
}

// Value of a top-level JSON member (number or string) by plain text search; display only.
std::string member(const std::string& json, const std::string& name) {
  const std::string key = "\"" + name + "\":";
  const std::size_t p = json.find(key);
  if (p == std::string::npos) return "?";
  std::size_t b = p + key.size(), e = b;
  if (json[b] == '"') {
    e = json.find('"', b + 1);
    return json.substr(b + 1, e - b - 1);
  }
  while (e < json.size() && json[e] != ',' && json[e] != '}') ++e;
  return json.substr(b, e - b);
}

}  // namespace

int main(int argc, char** argv) {
  std::string preset = "10k", file, write, machinePath = "fixtures/hsim/fusion/test_vmc_inch_g53.machine.json",
              jobPath = "tests/hsim/jobs/vise_fusion_large.job.json";
  std::string jsonOut;
  double finishStep = 0, finishStepover = 0, advance = 0, finishFeed = 0;
  int holes = 0;
  bool run = true, either = false;
  int showIssues = 5;
  for (int i = 1; i < argc; ++i) {
    const std::string a = argv[i];
    auto next = [&]() -> std::string { return i + 1 < argc ? argv[++i] : ""; };
    if (a == "--preset") preset = next();
    else if (a == "--file") file = next();
    else if (a == "--write") write = next();
    else if (a == "--no-run") run = false;
    else if (a == "--either") either = true;
    else if (a == "--machine") machinePath = next();
    else if (a == "--job") jobPath = next();
    else if (a == "--json") jsonOut = next();
    else if (a == "--finish-step") finishStep = std::atof(next().c_str());
    else if (a == "--finish-stepover") finishStepover = std::atof(next().c_str());
    else if (a == "--advance") advance = std::atof(next().c_str());
    else if (a == "--finish-feed") finishFeed = std::atof(next().c_str());
    else if (a == "--holes") holes = std::atoi(next().c_str());
    else if (a == "--issues") showIssues = std::atoi(next().c_str());
    else {
      std::fprintf(stderr, "unknown option %s\n", a.c_str());
      return 2;
    }
  }
  // bazel run starts in the runfiles tree; the workspace is where relative paths point.
  if (const char* ws = std::getenv("BUILD_WORKSPACE_DIRECTORY")) {
    auto abs = [&](std::string& p) {
      if (!p.empty() && p[0] != '/') p = std::string(ws) + "/" + p;
    };
    abs(machinePath);
    abs(jobPath);
    abs(file);
    abs(write);
    abs(jsonOut);
  }

  auto t0 = Clock::now();
  cam::hsim::LargeProgramOptions options = cam::hsim::largeProgramPreset(preset);
  if (finishStep > 0) options.finishStep = finishStep;
  if (finishStepover > 0) options.finishStepover = finishStepover;
  if (advance > 0) options.trochoidAdvance = advance;
  if (finishFeed > 0) options.finishFeed = finishFeed;
  if (holes > 0) options.holes = holes;
  const std::string program = file.empty() ? cam::hsim::fusionStyleLargeProgram(options) : readFile(file);
  const double genMs = std::chrono::duration<double, std::milli>(Clock::now() - t0).count();
  std::size_t lines = 0;
  for (char c : program) lines += c == '\n';
  std::printf("program: %s, %zu lines, %zu bytes (generated in %.0f ms)\n", file.empty() ? preset.c_str() : file.c_str(),
              lines, program.size(), genMs);
  if (!write.empty()) {
    std::ofstream(write, std::ios::binary) << program;
    std::printf("written to %s\n", write.c_str());
  }
  if (!run) return 0;

  std::string machine = readFile(machinePath);
  if (either) {
    const std::string from = "\"block_delete\": true", to = "\"block_delete\": \"either\"";
    const std::size_t p = machine.find(from);
    if (p == std::string::npos) {
      std::fprintf(stderr, "machine file has no %s\n", from.c_str());
      return 2;
    }
    machine.replace(p, from.size(), to);
  }
  const std::string job = readFile(jobPath);
  const long rssBefore = peakRssKiB();

  hsim_set_progress(&onProgress);
  t0 = Clock::now();
  gStageStart = t0;
  const char* json = hsim_run(machine.c_str(), job.c_str(), program.c_str(), 0, nullptr, nullptr);
  onProgress(99, 0);
  const double totalMs = std::chrono::duration<double, std::milli>(Clock::now() - t0).count();
  const std::string out = json;
  std::printf("status: %s (engine %s), motions %s, simulated %s\n", member(out, "status").c_str(),
              member(out, "engineStatus").c_str(), member(out, "motionCount").c_str(),
              member(out, "simulatedMotions").c_str());
  std::printf("summary: %s\n", member(out, "summary").c_str());
  std::printf("hsim_run: %.0f ms; stages (ms): 1 setup+prerun %.0f, 2 interpreter %.0f, 3 cycle time %.0f, "
              "4 V4 %.0f, 5 display %.0f, 6 write %.0f\n",
              totalMs, gStageMs[1], gStageMs[2], gStageMs[3], gStageMs[4], gStageMs[5], gStageMs[6]);
  std::printf("peak RSS at the end of each stage (MiB): 1 %ld, 2 %ld, 3 %ld, 4 %ld, 5 %ld, 6 %ld\n",
              gStagePeakKiB[1] / 1024, gStagePeakKiB[2] / 1024, gStagePeakKiB[3] / 1024, gStagePeakKiB[4] / 1024,
              gStagePeakKiB[5] / 1024, gStagePeakKiB[6] / 1024);
  // FNV-1a of the JSON and the blob, to compare runs byte for byte.
  auto fnv = [](const unsigned char* p, std::size_t n) {
    unsigned long long h = 1469598103934665603ull;
    for (std::size_t k = 0; k < n; ++k) h = (h ^ p[k]) * 1099511628211ull;
    return h;
  };
  std::printf("result: JSON %zu bytes (fnv %016llx), blob %u bytes (fnv %016llx)\n", out.size(),
              fnv(reinterpret_cast<const unsigned char*>(out.data()), out.size()), hsim_result_data_size(),
              fnv(hsim_result_data(), hsim_result_data_size()));
  if (!jsonOut.empty()) std::ofstream(jsonOut, std::ios::binary) << out;
  std::size_t issues = 0;
  for (std::size_t p = out.find("{\"stage\":"); p != std::string::npos; p = out.find("{\"stage\":", p + 1)) {
    if (static_cast<int>(issues) < showIssues) {
      const std::size_t e = out.find("\"message\":", p);
      const std::size_t me = out.find("\",\"", e + 11);
      std::printf("  issue: %s\n", out.substr(p, (me == std::string::npos ? e + 200 : me) - p + 1).c_str());
    }
    ++issues;
  }
  std::printf("issues: %zu\n", issues);
  std::printf("peak RSS: %ld MiB (before hsim_run %ld MiB)\n", peakRssKiB() / 1024, rssBefore / 1024);
  return 0;
}
