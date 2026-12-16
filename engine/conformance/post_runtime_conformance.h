// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
// Conformance suite for the PostRuntime port. Every backend (fake, Wasmtime adapter) registers
// it from its test main with a post that accepts every fixture stream:
//
//   cam::conformance::registerPostRuntimeSuite("wasmtime", factory, trivialPostPath);
//
// Cases check only what engine/ports/post_runtime.h promises: run() needs a loaded post,
// rejects an invalid stream, and turns every fixture stream into '\n'-terminated text that is
// byte-identical across runs and across runtime instances.
#pragma once

#include <functional>
#include <memory>
#include <string>

#include "engine/ports/post_runtime.h"

namespace cam::conformance {

using PostRuntimeFactory = std::function<std::unique_ptr<PostRuntime>()>;
void registerPostRuntimeSuite(const std::string& backendName, PostRuntimeFactory factory,
                              const std::string& postPath);

}  // namespace cam::conformance
