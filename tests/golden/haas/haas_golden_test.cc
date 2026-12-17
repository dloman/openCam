// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
// Golden test for the Haas post (package O3). For every fixture CLData stream: post it through
// the real sandboxed runtime (Wasmtime + CPython for WASI), compare with the golden file byte
// for byte, post it again to prove the bytes repeat, and interpret the program back with the V1
// interpreter to check it against the CLData (end points, hole depths, arc sweep limit, spindle
// limit). Also runs the post's Python unit tests inside the sandbox.
//
// To regenerate after an intended change: run the test, take the actual programs from
// bazel-testlogs/tests/golden/haas/haas_golden_test/test.outputs/, review every difference,
// and give the reason in the commit message (CLAUDE.md, golden files).
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <memory>
#include <string>
#include <variant>
#include <vector>

#include "engine/adapters/wasmtime/wasm_sandbox.h"
#include "engine/adapters/wasmtime/wasmtime_post_runtime.h"
#include "engine/fixtures/fixtures.h"
#include "engine/ports/cldata.h"
#include "engine/sim/interp/gcode_interpreter.h"
#include "engine/testing/cam_test.h"
#include "engine/testing/data_file.h"
#include "rules_cc/cc/runfiles/runfiles.h"

namespace cam {
namespace {

namespace fs = std::filesystem;
using adapters::SandboxRequest;
using adapters::SandboxResult;
using adapters::WasmSandbox;
using adapters::WasmtimePostConfig;
using adapters::WasmtimePostRuntime;
using rules_cc::cc::runfiles::Runfiles;

// Output has 3 decimals in mm: a written value is within 0.0005 of the CLData value.
constexpr double kTol = 0.0005 + 1e-9;

// --- locating the runtime files ----------------------------------------------------------

const Runfiles* runfiles() {
  static const std::unique_ptr<Runfiles> r(Runfiles::CreateForTest());
  return r.get();
}

std::string fromEnv(const char* envVar) {
  const char* rlocation = std::getenv(envVar);
  if (runfiles() == nullptr || rlocation == nullptr) {
    testing::reportFailure(__FILE__, __LINE__, std::string("cannot resolve runfile ") + envVar);
    return {};
  }
  return runfiles()->Rlocation(rlocation);
}

// python.wasm and its standard library come in through //engine/adapters/wasmtime:runtime_files.
// This package may not name //third_party (check_boundaries), so they are found by their path
// in the cpython_wasi repository (apparent name from MODULE.bazel).
std::string interpreterFile(const std::string& path) {
  return runfiles() == nullptr ? std::string() : runfiles()->Rlocation("cpython_wasi/" + path);
}

std::string realAncestor(const std::string& file, int levels) {
  fs::path p = fs::canonical(file);
  for (int i = 0; i < levels; ++i) p = p.parent_path();
  return p.string();
}

WasmtimePostConfig baseConfig() {
  WasmtimePostConfig c;
  c.pythonWasm = interpreterFile("python.wasm");
  c.pythonLib = realAncestor(interpreterFile("lib/python3.15/os.py"), 2);  // -> lib
  c.postApi = realAncestor(fromEnv("CAM_CAMPOST_DRIVER"), 2);              // -> python
  return c;
}

const WasmtimePostRuntime& haasRuntime() {
  static const std::unique_ptr<WasmtimePostRuntime> runtime = [] {
    auto r = WasmtimePostRuntime::create(baseConfig());
    if (!r.ok()) {
      std::fprintf(stderr, "cannot create runtime: %s\n", r.error().message.c_str());
      std::abort();
    }
    std::unique_ptr<WasmtimePostRuntime> rt = std::move(r).value();
    if (Status st = rt->load(fromEnv("CAM_HAAS_POST")); !st.ok()) {
      std::fprintf(stderr, "cannot load the Haas post: %s\n", st.error().message.c_str());
      std::abort();
    }
    return rt;
  }();
  return *runtime;
}

// --- Python unit tests of the post, inside the sandbox ----------------------------------

CAM_TEST(HaasPost, UnitTestsPassInsideTheSandbox) {
  const WasmtimePostConfig c = baseConfig();
  auto sandbox = WasmSandbox::create(c.pythonWasm);
  CAM_ASSERT(sandbox.ok());
  SandboxRequest req;
  req.argv = {"python", "-S", "-m", "unittest", "discover", "-s", "/haas/tests", "-t", "/haas/tests"};
  req.env = {{"PYTHONHOME", "/py"}, {"PYTHONPATH", "/api"}, {"PYTHONHASHSEED", "0"},
             {"PYTHONDONTWRITEBYTECODE", "1"}, {"PYTHONUTF8", "1"}};
  req.mounts = {{fs::canonical(c.pythonLib).string(), "/py/lib"},
                {fs::canonical(c.postApi).string(), "/api"},
                {realAncestor(fromEnv("CAM_HAAS_POST"), 1), "/haas"}};
  req.fuel = 1'000'000'000'000ull;
  req.memoryBytes = std::int64_t{512} << 20;
  req.maxOutputBytes = 1 << 20;
  auto r = sandbox.value()->run(req);
  CAM_ASSERT(r.ok());
  const bool passed = r.value().stop == SandboxResult::Stop::kExited && r.value().exitCode == 0;
  if (!passed) testing::reportFailure(__FILE__, __LINE__, "Haas post unit tests failed:\n" + r.value().err);
  CAM_EXPECT(r.value().err.find("\nOK") != std::string::npos);
}

// --- parse-back checks ------------------------------------------------------------------

bool near(Vec3 a, Vec3 b) {
  return std::fabs(a.x - b.x) <= kTol && std::fabs(a.y - b.y) <= kTol && std::fabs(a.z - b.z) <= kTol;
}

// Swept angle of an interpreted XY arc (the fixtures only have XY arcs).
double sweepOf(const sim::Motion& m) {
  const double a0 = std::atan2(m.from.y - m.center.y, m.from.x - m.center.x);
  const double a1 = std::atan2(m.to.y - m.center.y, m.to.x - m.center.x);
  const double twoPi = 2.0 * std::acos(-1.0);
  if (std::hypot(m.to.x - m.from.x, m.to.y - m.from.y) <= 1e-7) return twoPi;
  double s = m.ccw ? a1 - a0 : a0 - a1;
  while (s <= 0.0) s += twoPi;
  return s;
}

// `want` must appear in `have`, in order (other points may come between).
void expectSubsequence(const std::vector<Vec3>& want, const std::vector<Vec3>& have, const char* what,
                       const std::string& name) {
  std::size_t j = 0;
  for (std::size_t i = 0; i < want.size(); ++i) {
    while (j < have.size() && !near(want[i], have[j])) ++j;
    if (j == have.size()) {
      testing::reportFailure(__FILE__, __LINE__,
                             name + ": CLData " + what + " " + std::to_string(i) + " to (" +
                                 std::to_string(want[i].x) + ", " + std::to_string(want[i].y) + ", " +
                                 std::to_string(want[i].z) + ") not reached by the posted program");
      return;
    }
    ++j;
  }
}

void checkAgainstCldata(const std::string& name, const std::string& program, const cldata::Stream& stream,
                        const MachineDefinition& machine) {
  auto interp = sim::interpret(program);
  if (!interp.ok()) testing::reportFailure(__FILE__, __LINE__, name + ": " + interp.error().message);
  CAM_ASSERT(interp.ok());
  const sim::InterpResult& res = interp.value();
  CAM_EXPECT(res.reachedEnd);
  CAM_EXPECT(res.warnings.empty());

  std::vector<Vec3> wantFeeds, wantRapids;
  double minZ = 1e300;
  for (const auto& rec : stream) {
    if (const auto* l = std::get_if<cldata::Linear>(&rec)) wantFeeds.push_back(l->to);
    if (const auto* c = std::get_if<cldata::Circular>(&rec)) wantFeeds.push_back(c->to);
    if (const auto* r = std::get_if<cldata::Rapid>(&rec)) wantRapids.push_back(r->to);
    if (const auto* l = std::get_if<cldata::Linear>(&rec)) minZ = std::min(minZ, l->to.z);
    if (const auto* c = std::get_if<cldata::Circular>(&rec)) minZ = std::min(minZ, c->to.z);
    if (const auto* r = std::get_if<cldata::Rapid>(&rec)) minZ = std::min(minZ, r->to.z);
    if (const auto* p = std::get_if<cldata::ProgramStart>(&rec)) CAM_EXPECT(res.programNumber == p->programName);
    if (const auto* cy = std::get_if<cldata::Cycle>(&rec)) {
      minZ = std::min(minZ, cy->bottomZ);
      for (const Vec2& p : cy->points) {
        bool reached = false;
        for (const sim::Motion& m : res.motions) {
          if (!m.fromCycle || std::fabs(m.to.x - p.x) > kTol || std::fabs(m.to.y - p.y) > kTol) continue;
          if (m.kind == sim::MotionKind::kLinear && std::fabs(m.to.z - cy->bottomZ) <= kTol) reached = true;
        }
        if (!reached)
          testing::reportFailure(__FILE__, __LINE__, name + ": hole at (" + std::to_string(p.x) + ", " +
                                                         std::to_string(p.y) + ") not drilled to its bottom");
      }
    }
  }

  std::vector<Vec3> haveFeeds, haveRapids;
  for (const sim::Motion& m : res.motions) {
    if (m.kind == sim::MotionKind::kHome) continue;
    if (!m.fromCycle && (m.kind == sim::MotionKind::kLinear || m.kind == sim::MotionKind::kArc))
      haveFeeds.push_back(m.to);
    if (!m.fromCycle && m.kind == sim::MotionKind::kRapid) haveRapids.push_back(m.to);
    // Nothing goes deeper than the CLData does.
    if (!std::isnan(m.to.z) && m.to.z < minZ - kTol)
      testing::reportFailure(__FILE__, __LINE__, name + ": line " + std::to_string(m.line) + " goes below the CLData");
    if (m.kind == sim::MotionKind::kLinear || m.kind == sim::MotionKind::kArc) {
      CAM_EXPECT(m.spindleOn);
      CAM_EXPECT(m.spindleRpm > 0.0 && m.spindleRpm <= machine.maxSpindleRpm);
      CAM_EXPECT(m.tool > 0);
    }
    if (m.kind == sim::MotionKind::kArc && sweepOf(m) > machine.capabilities.maxArcSweepRad + 1e-9)
      testing::reportFailure(__FILE__, __LINE__, name + ": arc on line " + std::to_string(m.line) +
                                                     " sweeps more than the machine allows");
  }
  expectSubsequence(wantFeeds, haveFeeds, "feed move", name);
  expectSubsequence(wantRapids, haveRapids, "rapid", name);
}

// --- golden output ------------------------------------------------------------------------

struct GoldenCase {
  const char* name;
  cldata::Stream (*stream)();
};
const GoldenCase kGoldenCases[] = {
    {"simple_contour", fixtures::clSimpleContour},
    {"drill_cycle", fixtures::clDrillCycle},
    {"helix_ramp", fixtures::clHelixRamp},
    {"two_tools", fixtures::clTwoTools},
};

void checkGolden(const GoldenCase& g) {
  const std::string file = std::string("haas_") + g.name + ".nc";
  const MachineDefinition machine = fixtures::genericHaasVmc();
  auto out = haasRuntime().run(g.stream(), machine, {});
  if (!out.ok()) testing::reportFailure(__FILE__, __LINE__, out.error().message);
  CAM_ASSERT(out.ok());
  CAM_EXPECT(out.value().warnings.empty());
  const std::string& actual = out.value().program;

  auto again = haasRuntime().run(g.stream(), machine, {});
  CAM_ASSERT(again.ok());
  CAM_EXPECT(again.value().program == actual);  // byte-identical across runs

  checkAgainstCldata(g.name, actual, g.stream(), machine);

  const std::string golden = testing::readDataFile("tests/golden/haas/" + file);
  if (actual != golden) {
    std::size_t at = 0;
    while (at < actual.size() && at < golden.size() && actual[at] == golden[at]) ++at;
    std::string where = "(set TEST_UNDECLARED_OUTPUTS_DIR to save it)";
    if (const char* dir = std::getenv("TEST_UNDECLARED_OUTPUTS_DIR")) {
      const fs::path path = fs::path(dir) / file;
      std::ofstream(path, std::ios::binary) << actual;
      where = "actual output saved to " + path.string();
    }
    testing::reportFailure(__FILE__, __LINE__,
                           "golden mismatch for " + file + " at byte " + std::to_string(at) + " (sizes " +
                               std::to_string(actual.size()) + " and " + std::to_string(golden.size()) +
                               "); " + where);
  }
}

CAM_TEST(HaasPost, GoldenSimpleContour) { checkGolden(kGoldenCases[0]); }
CAM_TEST(HaasPost, GoldenDrillCycle) { checkGolden(kGoldenCases[1]); }
CAM_TEST(HaasPost, GoldenHelixRamp) { checkGolden(kGoldenCases[2]); }
CAM_TEST(HaasPost, GoldenTwoTools) { checkGolden(kGoldenCases[3]); }

// Machine limits through the real runtime: a spindle over the maximum is clamped with a warning.
CAM_TEST(HaasPost, SpindleClampedToMachineMaximum) {
  cldata::Stream s = fixtures::clSimpleContour();
  for (auto& r : s)
    if (auto* sp = std::get_if<cldata::Spindle>(&r)) sp->rpm = 15000.0;
  auto out = haasRuntime().run(s, fixtures::genericHaasVmc(), {});
  CAM_ASSERT(out.ok());
  CAM_EXPECT(out.value().program.find("S12000 M03") != std::string::npos);
  CAM_EXPECT(out.value().program.find("S15000") == std::string::npos);
  CAM_EXPECT(out.value().warnings.size() == 1);
  auto refused = haasRuntime().run(s, fixtures::genericHaasVmc(), {{"clamp_spindle", "false"}});
  CAM_ASSERT(!refused.ok());
  CAM_EXPECT(refused.error().code == ErrorCode::kUnsupported);
}

}  // namespace
}  // namespace cam
