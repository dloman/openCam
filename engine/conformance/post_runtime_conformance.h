// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
// Conformance suite for the PostRuntime port. Every backend (fake, Wasmtime adapter) registers
// it from its test main with a post that accepts every fixture stream:
//
//   cam::conformance::registerPostRuntimeSuite("wasmtime", factory, trivialPostPath,
//                                              machineEchoPostPath);
//
// Cases check only what engine/ports/post_runtime.h promises: run() needs a loaded post,
// rejects an invalid stream, and turns every fixture stream into '\n'-terminated text that is
// byte-identical across runs and across runtime instances.
//
// Backends that hand the machine to real posts also pass `machineEchoPostPath`
// (post/runtime/testdata/machine_echo_post.py): a post that writes back the RFC 0007 fields it
// received. The case "MachineRoundTripsKinematics" then checks that every link, the spindle,
// workpiece link, kinematic type, tool-change position, and the new capabilities of
// fixtures::genericTrunnionAC() reach the post exactly. Backends that ignore the machine (the
// fake) leave it empty and the case is not registered.
#pragma once

#include <functional>
#include <memory>
#include <string>

#include "engine/ports/post_runtime.h"

namespace cam::conformance {

using PostRuntimeFactory = std::function<std::unique_ptr<PostRuntime>()>;
void registerPostRuntimeSuite(const std::string& backendName, PostRuntimeFactory factory,
                              const std::string& postPath, const std::string& machineEchoPostPath = "");

}  // namespace cam::conformance
