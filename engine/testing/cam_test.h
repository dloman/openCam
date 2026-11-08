// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
// Thin test wrapper. All engine tests use these macros, never a framework directly,
// so suites can move to GoogleTest (or another framework) by changing this file only.
//
//   CAM_TEST(SuiteName, TestName) { CAM_EXPECT(x == 1); CAM_EXPECT_NEAR(a, b, 1e-9); }
//
// Conformance suites register parameterized cases with registerTest() at runtime.
#pragma once

#include <functional>
#include <sstream>
#include <string>
#include <vector>

namespace cam::testing {

struct TestCase {
  std::string name;
  std::function<void()> body;
};

std::vector<TestCase>& registry();
void registerTest(std::string name, std::function<void()> body);
void reportFailure(const char* file, int line, const std::string& message);
int runAllTests(int argc, char** argv);

struct AutoRegister {
  AutoRegister(const char* suite, const char* name, void (*fn)()) {
    registerTest(std::string(suite) + "." + name, fn);
  }
};

}  // namespace cam::testing

#define CAM_TEST(suite, name)                                                        \
  static void cam_test_##suite##_##name();                                           \
  static ::cam::testing::AutoRegister cam_test_reg_##suite##_##name(#suite, #name,   \
                                                                    &cam_test_##suite##_##name); \
  static void cam_test_##suite##_##name()

#define CAM_EXPECT(cond)                                                             \
  do {                                                                               \
    if (!(cond)) ::cam::testing::reportFailure(__FILE__, __LINE__, "expected: " #cond); \
  } while (0)

#define CAM_EXPECT_NEAR(a, b, tol)                                                   \
  do {                                                                               \
    const double cam_a_ = (a), cam_b_ = (b), cam_t_ = (tol);                         \
    if (!(cam_a_ - cam_b_ <= cam_t_ && cam_b_ - cam_a_ <= cam_t_)) {                 \
      std::ostringstream cam_os_;                                                    \
      cam_os_ << "expected " #a " (" << cam_a_ << ") near " #b " (" << cam_b_       \
              << ") within " << cam_t_;                                              \
      ::cam::testing::reportFailure(__FILE__, __LINE__, cam_os_.str());              \
    }                                                                                \
  } while (0)

// Stops the current test case if cond is false (use before dereferencing results).
#define CAM_ASSERT(cond)                                                             \
  do {                                                                               \
    if (!(cond)) {                                                                   \
      ::cam::testing::reportFailure(__FILE__, __LINE__, "assertion failed: " #cond); \
      return;                                                                        \
    }                                                                                \
  } while (0)
