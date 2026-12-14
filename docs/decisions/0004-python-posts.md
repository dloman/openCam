# 0004 Post processors are Python, run sandboxed in WebAssembly

Status: accepted. Date: 2026-12-14. Decided by the founder (task H3).

## Problem

O2 needs a scripting language for post processors before the post runtime can be built. The
two candidates were Python and JavaScript (QuickJS). The `PostRuntime` port requires that posts
get no file, network, or process access. CPython embedded directly in our process cannot meet
that: audit hooks and restricted builtins are not a security boundary.

## Decision

1. **Posts are Python.** JavaScript posts are not supported.
2. **FreeCAD's post processors are the starting point.** They are Python and LGPL-2.1-or-later,
   which combines with AGPL-3.0. O3 and later posts port them with their notices kept and
   `derived_from` recorded in the registry (decision 0002). FreeCAD posts call FreeCAD's own
   path objects, so O2 provides a small compatibility layer so ported posts need as few edits as
   possible.
3. **Python runs as WebAssembly in an embedded Wasmtime runtime.** O2 embeds Wasmtime (C API)
   in an adapter under `post/runtime/adapters/wasmtime` and runs a pinned CPython build for
   WASI (`python.wasm`; wasm32-wasi is a supported CPython platform). The WebAssembly boundary
   is the sandbox:
   - **Files:** only the Python standard library and the post's own directory are mounted,
     both read-only. Nothing else on the host is visible.
   - **Network and processes:** not provided. WASI preview 1 has no sockets or process
     spawning, and the host grants no extra imports.
   - **Data in and out:** the CLData stream goes in on stdin as JSON Lines (O1 codec), with the
     machine definition and post properties; the program text comes back on stdout and
     warnings on stderr.
   - **Limits:** fuel or epoch interruption stops runaway posts, and a store limiter caps memory.
     Both report a clear error.
4. **Wasmtime over WasmEdge.** Both would work. Wasmtime has the more mature C API, fuel and
   epoch interruption, and NaN canonicalization for deterministic floating point. It is backed by
   the Bytecode Alliance and has a strong security record. WasmEdge stays the fallback; the
   choice is hidden behind the port either way.

## Determinism

The host controls everything a post can observe: no real clock (fixed time), a fixed seed for
`random_get`, `PYTHONHASHSEED=0`, and NaN canonicalization turned on. Posts must still follow the
project rules: no wall clock, no unseeded randomness, no iteration over unordered containers into
output, and fixed number formatting.

## Port change

Comment-only change to `engine/ports/post_runtime.h`: the backend line names Python under
Wasmtime. The sandbox contract (no file, network, or process access) is unchanged. No signature
changes, so no fake or conformance suite changes.

## Alternatives considered

- **CPython embedded directly:** simplest, but posts would have to be trusted code because
  in-process CPython cannot be sandboxed. Rejected in favor of the WebAssembly sandbox.
- **JavaScript (QuickJS):** small and truly sandboxed, but gives up direct reuse of FreeCAD's
  posts and the language most machinists know. Rejected.
- **WasmEdge:** viable; see point 4.

## Consequences

- **Pure Python only.** Posts cannot use C extension modules. FreeCAD's posts are pure Python.
- **Startup time.** Instantiating python.wasm costs time on every post run. O2 caches the
  compiled module (Wasmtime serialization) and should measure run time against the fixture
  streams.
- **Build.** O2 pins Wasmtime's prebuilt C API archives for Linux and Windows (or builds it with
  rules_rust) and the python.wasm build with its standard library, by version and sha256, and
  registers both in `tools/deps_registry/registry.yaml`.
- **Licenses.** Wasmtime is `Apache-2.0 WITH LLVM-exception` and CPython is `PSF-2.0`. Neither
  is on the registry's `approved_licenses` list yet. Both are compatible with AGPL-3.0 (the LLVM
  exception only adds permissions), but adding them to the list goes through the lawyer-review
  checklist before O2 registers them.
