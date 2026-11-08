// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
#include "engine/testing/cam_test.h"

#include <cstdio>
#include <cstring>

namespace cam::testing {
namespace {
int g_failures_in_current = 0;
}

std::vector<TestCase>& registry() {
  static std::vector<TestCase> r;
  return r;
}

void registerTest(std::string name, std::function<void()> body) {
  registry().push_back({std::move(name), std::move(body)});
}

void reportFailure(const char* file, int line, const std::string& message) {
  ++g_failures_in_current;
  std::fprintf(stderr, "  %s:%d: %s\n", file, line, message.c_str());
}

int runAllTests(int argc, char** argv) {
  const char* filter = nullptr;
  for (int i = 1; i < argc; ++i)
    if (std::strncmp(argv[i], "--filter=", 9) == 0) filter = argv[i] + 9;
  int failed = 0, run = 0;
  for (const auto& t : registry()) {
    if (filter && t.name.find(filter) == std::string::npos) continue;
    g_failures_in_current = 0;
    ++run;
    t.body();
    if (g_failures_in_current) {
      ++failed;
      std::fprintf(stderr, "[FAIL] %s\n", t.name.c_str());
    } else {
      std::fprintf(stdout, "[ OK ] %s\n", t.name.c_str());
    }
  }
  std::fprintf(stdout, "%d tests, %d failed\n", run, failed);
  return failed == 0 ? 0 : 1;
}

}  // namespace cam::testing
