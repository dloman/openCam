// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
// WasmSandbox: runs a WASI command module (python.wasm) under Wasmtime with no ambient
// authority. Internal to the Wasmtime adapter (package O2, decision 0004); no Wasmtime types
// appear in this header.
//
// Contract
//   Isolation: the guest sees only the directories in `mounts`, read-only; no network, no
//     processes, no host environment variables or arguments beyond those given.
//   Determinism: every clock reads a fixed instant that advances 1 us per read; random_get
//     returns a fixed xorshift sequence that restarts for every run; poll_oneoff (sleep) fails
//     with ENOTSUP; NaN bit patterns are canonicalized. Same request -> same result on every
//     host.
//   Limits: `fuel` bounds the instructions executed (out of fuel -> stop = kFuel);
//     `memoryBytes` bounds linear memory (allocation fails inside the guest); stdout and stderr
//     are each capped at `maxOutputBytes` (stop = kOutputLimit once exceeded).
//   Thread safety: run() is const and may be called from several threads at once.
#pragma once

#include <cstdint>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "engine/types/result.h"

namespace cam::adapters {

struct Mount {
  std::string hostDir;    // existing host directory (resolved to its real path by the caller)
  std::string guestPath;  // absolute path inside the sandbox, e.g. "/post"
};

struct SandboxRequest {
  std::vector<std::string> argv;  // argv[0] is the program name
  std::vector<std::pair<std::string, std::string>> env;
  std::string stdinBytes;
  std::vector<Mount> mounts;
  std::uint64_t fuel = 0;
  std::int64_t memoryBytes = 0;
  std::size_t maxOutputBytes = 0;
};

struct SandboxResult {
  enum class Stop { kExited, kFuel, kOutputLimit, kTrap };
  Stop stop = Stop::kExited;
  int exitCode = 0;          // valid when stop == kExited
  std::string trapMessage;   // valid when stop == kTrap
  std::string out;           // guest stdout
  std::string err;           // guest stderr
  std::uint64_t fuelUsed = 0;
};

class WasmSandbox {
 public:
  // Reads and compiles the module (about a second for python.wasm). kNotFound when the file
  // cannot be read, kInternal when Wasmtime rejects it.
  static Result<std::shared_ptr<const WasmSandbox>> create(const std::string& wasmPath);
  ~WasmSandbox();
  WasmSandbox(const WasmSandbox&) = delete;
  WasmSandbox& operator=(const WasmSandbox&) = delete;

  // Instantiates a fresh copy of the module and runs its _start. Errors only for host-side
  // failures (bad mount, instantiation); guest failures are reported in SandboxResult.
  Result<SandboxResult> run(const SandboxRequest& request) const;

 private:
  struct Impl;
  explicit WasmSandbox(std::unique_ptr<Impl> impl);
  std::unique_ptr<Impl> impl_;
};

}  // namespace cam::adapters
