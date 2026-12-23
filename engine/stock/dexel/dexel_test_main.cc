// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
// Test entry point for package V12 (native and WebAssembly): runs every CAM_TEST linked in.
#include "engine/testing/cam_test.h"

int main(int argc, char** argv) { return cam::testing::runAllTests(argc, argv); }
