// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
// WasmtimePostRuntime: PostRuntime backed by CPython for WASI running in Wasmtime (package O2,
// decision 0004). Posts are Python files defining `class Post(campost.Post)` (API in
// post/runtime/python/campost).
//
// Contract (in addition to engine/ports/post_runtime.h)
//   load(path): `path` is a .py file. Its directory is mounted read-only at /post; the file is
//     imported once to check it (kNotFound if missing, kParse on a syntax or import error).
//   run(): a fresh interpreter per call; the stream is validated first (kInvalidArgument).
//     Errors: kParse (a bug in the post, with file:line and record index), kUnsupported (the post
//     raised campost.Unsupported), kInvalidArgument (a record the API rejects as unsafe, e.g. an
//     arc whose radii differ), kCancelled (fuel, memory, or output limit reached), kInternal
//     (interpreter failure).
//   Sandbox: the guest sees only the Python standard library (/py/lib), the post API (/api), and
//     the post's directory (/post), all read-only. No network, processes, host clock, or host
//     entropy (see wasm_sandbox.h).
//   Determinism: byte-identical output for the same stream, post, properties, and machine on
//     every host. Fuel counts instructions, so a limit is hit at the same point everywhere.
//   Thread safety: run() is const and may be called concurrently.
#pragma once

#include <cstdint>
#include <memory>
#include <string>

#include "engine/ports/post_runtime.h"
#include "engine/types/result.h"

namespace cam::adapters {

class WasmSandbox;

struct WasmtimePostConfig {
  std::string pythonWasm;  // python.wasm (CPython built for WASI)
  std::string pythonLib;   // host directory holding python3.15/ (the standard library)
  std::string postApi;     // host directory holding the campost/ package
  // Execution budget per run(), in Wasmtime fuel units (about one per WebAssembly instruction;
  // interpreter start-up uses about 2.5e9). The default allows roughly two minutes of work.
  std::uint64_t fuel = 1'000'000'000'000ull;
  std::int64_t memoryBytes = std::int64_t{1} << 30;  // guest linear memory cap
  std::size_t maxOutputBytes = std::size_t{256} << 20;  // program text cap
};

class WasmtimePostRuntime final : public PostRuntime {
 public:
  // Compiles python.wasm (about a second) and checks the directories exist.
  static Result<std::unique_ptr<WasmtimePostRuntime>> create(const WasmtimePostConfig& config);

  // Another runtime sharing this one's compiled interpreter, with no post loaded.
  std::unique_ptr<WasmtimePostRuntime> share() const;

  Status load(const std::string& postPath) override;
  Result<PostOutput> run(const cldata::Stream& stream, const MachineDefinition& machine,
                         const PostProperties& properties) const override;

 private:
  WasmtimePostRuntime(WasmtimePostConfig config, std::shared_ptr<const WasmSandbox> sandbox);
  Result<PostOutput> invoke(const std::string& stdinBytes) const;

  WasmtimePostConfig config_;
  std::shared_ptr<const WasmSandbox> sandbox_;
  std::string postDir_;   // host directory mounted at /post; empty until load() succeeds
  std::string postFile_;  // file name inside postDir_
};

}  // namespace cam::adapters
