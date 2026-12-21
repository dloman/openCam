// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
// Tests for the Wasmtime post runtime (package O2): campost unit tests run inside the sandbox,
// golden output of a trivial post for every fixture stream (the same bytes on every platform),
// error reporting, sandbox escapes, limits, and the PostRuntime conformance suite.
#include "engine/adapters/wasmtime/wasmtime_post_runtime.h"

#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <memory>
#include <string>
#include <vector>

#include "engine/adapters/wasmtime/wasm_sandbox.h"
#include "engine/conformance/post_runtime_conformance.h"
#include "engine/fixtures/fixtures.h"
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

// --- locating the runtime files ----------------------------------------------------------

std::string runfile(const char* envVar) {
  static const std::unique_ptr<Runfiles> runfiles(Runfiles::CreateForTest());
  const char* rlocation = std::getenv(envVar);
  if (runfiles == nullptr || rlocation == nullptr) {
    testing::reportFailure(__FILE__, __LINE__, std::string("cannot resolve runfile ") + envVar);
    return {};
  }
  return runfiles->Rlocation(rlocation);
}

// Directory `levels` above a runfile, as a real path (runfiles trees hold symlinks).
std::string realAncestor(const char* envVar, int levels) {
  fs::path p = fs::canonical(runfile(envVar));
  for (int i = 0; i < levels; ++i) p = p.parent_path();
  return p.string();
}

WasmtimePostConfig baseConfig() {
  WasmtimePostConfig c;
  c.pythonWasm = runfile("CAM_PYTHON_WASM");
  c.pythonLib = realAncestor("CAM_PYTHON_STDLIB_MARKER", 2);  // lib/python3.15/os.py -> lib
  c.postApi = realAncestor("CAM_CAMPOST_DRIVER", 2);          // python/campost/driver.py -> python
  return c;
}

const WasmtimePostRuntime& compiled() {
  static const std::unique_ptr<WasmtimePostRuntime> runtime = [] {
    const auto t0 = std::chrono::steady_clock::now();
    auto r = WasmtimePostRuntime::create(baseConfig());
    if (!r.ok()) {
      std::fprintf(stderr, "cannot create runtime: %s\n", r.error().message.c_str());
      std::abort();
    }
    std::printf("[timing] compile python.wasm: %.2f s\n",
                std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count());
    return std::move(r).value();
  }();
  return *runtime;
}

std::unique_ptr<WasmtimePostRuntime> fresh() { return compiled().share(); }

std::unique_ptr<WasmtimePostRuntime> withLimits(std::uint64_t fuel, std::int64_t memory, std::size_t output) {
  WasmtimePostConfig c = baseConfig();
  c.fuel = fuel;
  c.memoryBytes = memory;
  c.maxOutputBytes = output;
  auto r = WasmtimePostRuntime::create(c);
  return r.ok() ? std::move(r).value() : nullptr;
}

std::string testPost(const std::string& name) {
  return testing::dataFilePath("post/runtime/testdata/" + name);
}

bool contains(const std::string& text, const std::string& part) { return text.find(part) != std::string::npos; }

void expectError(const Error& e, ErrorCode code, const std::string& part, int line) {
  if (e.code != code || !contains(e.message, part))
    testing::reportFailure(__FILE__, line,
                           std::string("expected ") + toString(code) + " containing '" + part + "', got " +
                               toString(e.code) + ": " + e.message);
}

// --- campost unit tests, run inside the sandbox -----------------------------------------------

CAM_TEST(WasmtimePost, CampostUnitTestsPassInsideTheSandbox) {
  const WasmtimePostConfig c = baseConfig();
  auto sandbox = WasmSandbox::create(c.pythonWasm);
  CAM_ASSERT(sandbox.ok());
  SandboxRequest req;
  req.argv = {"python", "-S", "-m", "unittest", "discover", "-s", "/tests", "-t", "/tests"};
  req.env = {{"PYTHONHOME", "/py"}, {"PYTHONPATH", "/api"}, {"PYTHONHASHSEED", "0"},
             {"PYTHONDONTWRITEBYTECODE", "1"}, {"PYTHONUTF8", "1"}};
  req.mounts = {{fs::canonical(c.pythonLib).string(), "/py/lib"},
                {fs::canonical(c.postApi).string(), "/api"},
                {realAncestor("CAM_CAMPOST_TEST", 1), "/tests"}};
  req.fuel = 1'000'000'000'000ull;
  req.memoryBytes = std::int64_t{512} << 20;
  req.maxOutputBytes = 1 << 20;
  auto r = sandbox.value()->run(req);
  CAM_ASSERT(r.ok());
  const bool passed = r.value().stop == SandboxResult::Stop::kExited && r.value().exitCode == 0;
  if (!passed) testing::reportFailure(__FILE__, __LINE__, "campost unit tests failed:\n" + r.value().err);
  CAM_EXPECT(contains(r.value().err, "\nOK"));
}

// --- golden output: same bytes on every platform ------------------------------------------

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
  auto runtime = fresh();
  CAM_ASSERT(runtime->load(testPost("trivial_post.py")).ok());
  const auto t0 = std::chrono::steady_clock::now();
  auto out = runtime->run(g.stream(), fixtures::genericHaasVmc(), {});
  std::printf("[timing] trivial post, %s: %.3f s\n", g.name,
              std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count());
  if (!out.ok()) testing::reportFailure(__FILE__, __LINE__, out.error().message);
  CAM_ASSERT(out.ok());
  CAM_EXPECT(out.value().warnings.empty());
  const std::string golden = testing::readDataFile(std::string("post/runtime/testdata/golden/trivial_") + g.name + ".nc");
  if (out.value().program != golden) {
    const std::string& actual = out.value().program;
    std::size_t at = 0;
    while (at < actual.size() && at < golden.size() && actual[at] == golden[at]) ++at;
    const auto byteAt = [](const std::string& t, std::size_t i) {
      return i < t.size() ? std::to_string(static_cast<unsigned char>(t[i])) : std::string("end");
    };
    testing::reportFailure(__FILE__, __LINE__,
                           "first difference at byte " + std::to_string(at) + ": actual " + byteAt(actual, at) +
                               ", golden " + byteAt(golden, at) + " (sizes " + std::to_string(actual.size()) +
                               " and " + std::to_string(golden.size()) + ")");
    std::string where = "(set TEST_UNDECLARED_OUTPUTS_DIR to save it)";
    if (const char* dir = std::getenv("TEST_UNDECLARED_OUTPUTS_DIR")) {
      const fs::path path = fs::path(dir) / (std::string("trivial_") + g.name + ".nc");
      std::ofstream(path, std::ios::binary) << out.value().program;
      where = "actual output saved to " + path.string();
    }
    testing::reportFailure(__FILE__, __LINE__, std::string("golden mismatch for ") + g.name + "; " + where);
  }
}

CAM_TEST(WasmtimePost, GoldenSimpleContour) { checkGolden(kGoldenCases[0]); }
CAM_TEST(WasmtimePost, GoldenDrillCycle) { checkGolden(kGoldenCases[1]); }
CAM_TEST(WasmtimePost, GoldenHelixRamp) { checkGolden(kGoldenCases[2]); }
CAM_TEST(WasmtimePost, GoldenTwoTools) { checkGolden(kGoldenCases[3]); }

CAM_TEST(WasmtimePost, InchOutputConvertsAtThePost) {
  auto runtime = fresh();
  CAM_ASSERT(runtime->load(testPost("trivial_post.py")).ok());
  cldata::Stream s = fixtures::clSimpleContour();
  std::get<cldata::ProgramStart>(s.front()).metric = false;
  auto out = runtime->run(s, fixtures::genericHaasVmc(), {});
  CAM_ASSERT(out.ok());
  CAM_EXPECT(contains(out.value().program, "G20 G90"));
  CAM_EXPECT(contains(out.value().program, "X-0.5906 Y-0.1969 Z0.9843"));  // (-15, -5, 25) mm
}

// --- errors ---------------------------------------------------------------------------

CAM_TEST(WasmtimePost, LoadErrors) {
  auto runtime = fresh();
  expectError(runtime->load(testPost("does_not_exist.py")).error(), ErrorCode::kNotFound, "not found", __LINE__);
  expectError(runtime->load(testPost("golden/trivial_two_tools.nc")).error(), ErrorCode::kInvalidArgument,
              ".py", __LINE__);
  expectError(runtime->load(testPost("syntax_error_post.py")).error(), ErrorCode::kParse,
              "syntax_error_post.py:6: SyntaxError", __LINE__);
  expectError(runtime->load(testPost("no_class_post.py")).error(), ErrorCode::kParse, "class Post", __LINE__);
  // A failed load leaves the runtime without a post.
  expectError(runtime->run(fixtures::clSimpleContour(), fixtures::genericHaasVmc(), {}).error(),
              ErrorCode::kInvalidArgument, "no post loaded", __LINE__);
}

CAM_TEST(WasmtimePost, ScriptErrorReportsFileLineAndRecord) {
  auto runtime = fresh();
  CAM_ASSERT(runtime->load(testPost("runtime_error_post.py")).ok());
  auto out = runtime->run(fixtures::clSimpleContour(), fixtures::genericHaasVmc(), {});
  CAM_ASSERT(!out.ok());
  // Record 5 is the first Rapid in clSimpleContour.
  expectError(out.error(), ErrorCode::kParse, "record 5 (Rapid): /post/runtime_error_post.py:15: ZeroDivisionError",
              __LINE__);
}

CAM_TEST(WasmtimePost, UnhandledRecordIsUnsupportedNotDropped) {
  auto runtime = fresh();
  CAM_ASSERT(runtime->load(testPost("partial_post.py")).ok());
  auto out = runtime->run(fixtures::clSimpleContour(), fixtures::genericHaasVmc(), {});
  CAM_ASSERT(!out.ok());
  expectError(out.error(), ErrorCode::kUnsupported, "record 1 (SectionStart)", __LINE__);
}

CAM_TEST(WasmtimePost, InconsistentArcIsRejected) {
  auto runtime = fresh();
  CAM_ASSERT(runtime->load(testPost("trivial_post.py")).ok());
  cldata::Stream s = fixtures::clSimpleContour();
  for (auto& r : s) {
    if (auto* c = std::get_if<cldata::Circular>(&r)) {
      c->to.y += 0.5;  // end no longer on the circle
      break;
    }
  }
  auto out = runtime->run(s, fixtures::genericHaasVmc(), {});
  CAM_ASSERT(!out.ok());
  expectError(out.error(), ErrorCode::kInvalidArgument, "radius", __LINE__);
}

// --- sandbox ----------------------------------------------------------------------------

Result<PostOutput> attempt(WasmtimePostRuntime& runtime, const std::string& what) {
  if (Status st = runtime.load(testPost("hostile_post.py")); !st.ok()) return st.error();
  return runtime.run(fixtures::clSimpleContour(), fixtures::genericHaasVmc(), {{"attempt", what}});
}

CAM_TEST(WasmtimePost, SandboxBlocksFileNetworkAndProcessAccess) {
  struct Case {
    const char* attempt;
    const char* error;
  };
  const Case cases[] = {
      {"read_host_file", "FileNotFoundError"}, {"escape_mount", "PermissionError"},
      {"write_post_dir", "PermissionError"},   {"write_stdlib", "PermissionError"},
      {"list_root", "FileNotFoundError"},      {"socket", "socket"},
      {"subprocess", "processes"},             {"ctypes", "ModuleNotFoundError"},
      {"sleep", "OSError"},
  };
  auto runtime = fresh();
  for (const Case& c : cases) {
    const auto t0 = std::chrono::steady_clock::now();
    auto out = attempt(*runtime, c.attempt);
    const double seconds = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
    if (out.ok()) {
      testing::reportFailure(__FILE__, __LINE__, std::string("sandbox allowed ") + c.attempt);
      continue;
    }
    expectError(out.error(), ErrorCode::kParse, c.error, __LINE__);
    CAM_EXPECT(seconds < 10.0);
  }
  CAM_EXPECT(!fs::exists(fs::path(testPost("written_by_post.txt"))));
}

CAM_TEST(WasmtimePost, SandboxEnvironmentIsFixed) {
  auto runtime = fresh();
  auto a = attempt(*runtime, "report_environment");
  auto b = attempt(*runtime, "report_environment");
  CAM_ASSERT(a.ok() && b.ok());
  const std::string& p = a.value().program;
  CAM_EXPECT(contains(p, "ENV PYTHONDONTWRITEBYTECODE,PYTHONHASHSEED,PYTHONHOME,PYTHONIOENCODING,PYTHONPATH,"
                         "PYTHONSAFEPATH,PYTHONUTF8\n"));
  CAM_EXPECT(contains(p, "YEAR 2000\n"));
  CAM_EXPECT(p == b.value().program);  // same random numbers and hashes every run
}

CAM_TEST(WasmtimePost, PrintGoesToWarningsNotTheProgram) {
  auto runtime = fresh();
  auto out = attempt(*runtime, "print");
  CAM_ASSERT(out.ok());
  CAM_EXPECT(out.value().program == "PROGRAM\n");
  CAM_ASSERT(out.value().warnings.size() == 1);
  CAM_EXPECT(out.value().warnings[0] == "post printed: debug output from the post");
}

CAM_TEST(WasmtimePost, EndlessLoopStoppedByFuel) {
  auto runtime = withLimits(20'000'000'000ull, std::int64_t{256} << 20, 1 << 20);
  CAM_ASSERT(runtime != nullptr);
  auto out = attempt(*runtime, "loop_forever");
  CAM_ASSERT(!out.ok());
  expectError(out.error(), ErrorCode::kCancelled, "fuel", __LINE__);
}

CAM_TEST(WasmtimePost, MemoryHogStoppedByLimit) {
  auto runtime = withLimits(1'000'000'000'000ull, std::int64_t{256} << 20, 1 << 20);
  CAM_ASSERT(runtime != nullptr);
  auto out = attempt(*runtime, "use_all_memory");
  CAM_ASSERT(!out.ok());
  expectError(out.error(), ErrorCode::kCancelled, "memory", __LINE__);
}

CAM_TEST(WasmtimePost, OutputFloodStoppedByLimit) {
  auto runtime = withLimits(1'000'000'000'000ull, std::int64_t{256} << 20, 1 << 20);
  CAM_ASSERT(runtime != nullptr);
  auto out = attempt(*runtime, "flood_output");
  CAM_ASSERT(!out.ok());
  expectError(out.error(), ErrorCode::kCancelled, "output", __LINE__);
}

CAM_TEST(WasmtimePost, RunawayRecursionIsReported) {
  auto runtime = fresh();
  auto out = attempt(*runtime, "recurse_forever");
  CAM_ASSERT(!out.ok());
  CAM_EXPECT(contains(out.error().message, "ecursion"));
}

}  // namespace
}  // namespace cam

int main(int argc, char** argv) {
  cam::conformance::registerPostRuntimeSuite(
      "wasmtime", [] { return std::unique_ptr<cam::PostRuntime>(cam::compiled().share()); },
      cam::testPost("trivial_post.py"), cam::testPost("machine_echo_post.py"));
  return cam::testing::runAllTests(argc, argv);
}
