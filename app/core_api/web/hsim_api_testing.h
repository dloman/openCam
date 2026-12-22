// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
//
// Test hooks of the hsim C API implementation (hsim_api.cc). Not part of the C API: native tests
// only, never exported to the browser.
#pragma once

namespace cam::hsim {

// On (the default): hsim_run() streams V4's swept paths into the display as V4 makes them
// (SimOptions::sweptPathSink, Scene::begin / addSweptPath / finish). Off: V4 keeps them in its
// result and the display is built afterwards (Scene::build). The output is byte-identical either
// way; tests compare the two.
void setStreamSweptPathsForTesting(bool on);

}  // namespace cam::hsim
