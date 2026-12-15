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
   in the adapter `engine/adapters/wasmtime` (third-party code may only be reached from
   `engine/adapters/`) and runs a pinned CPython build for WASI (`python.wasm`; wasm32-wasi is
   a supported CPython platform). The post API that posts import (`campost`) lives in
   `post/runtime/python`. The WebAssembly boundary is the sandbox:
   - **Files:** only the Python standard library and the post's own directory are mounted,
     both read-only. Nothing else on the host is visible.
   - **Network and processes:** not provided. WASI preview 1 has no sockets or process
     spawning, and the host grants no extra imports.
   - **Data in and out:** the CLData stream goes in on stdin as JSON Lines (O1 codec), with the
     machine definition and post properties; the program text comes back on stdout and
     warnings on stderr.
   - **Limits:** fuel stops runaway posts (fuel counts instructions, so a limit is hit at the
     same point on every host, unlike a wall-clock timeout), a store limiter caps memory, and
     the program text is capped in size. Each reports a clear error.
4. **Wasmtime over WasmEdge.** Both would work. Wasmtime has the more mature C API, fuel and
   epoch interruption, and NaN canonicalization for deterministic floating point. It is backed by
   the Bytecode Alliance and has a strong security record. WasmEdge stays the fallback; the
   choice is hidden behind the port either way.

## Determinism

The host controls everything a post can observe: every clock reads 2000-01-01T00:00:00Z and
advances 1 us per read, `random_get` returns a fixed sequence, sleeping is refused (it would
wait on the real clock, which fuel does not count), `PYTHONHASHSEED=0`, and NaN
canonicalization is on. Posts must still follow the project rules: no unseeded randomness, no
iteration over unordered containers into output, no reliance on directory listing order or file
timestamps, and fixed number formatting.

## Port change

Comment-only change to `engine/ports/post_runtime.h`: the backend line names Python under
Wasmtime. The sandbox contract (no file, network, or process access) is unchanged. No signature
changes. O2 adds the first PostRuntime conformance suite (`engine/conformance`), which the fake
and the Wasmtime adapter both pass.

## Alternatives considered

- **CPython embedded directly:** simplest, but posts would have to be trusted code because
  in-process CPython cannot be sandboxed. Rejected in favor of the WebAssembly sandbox.
- **JavaScript (QuickJS):** small and truly sandboxed, but gives up direct reuse of FreeCAD's
  posts and the language most machinists know. Rejected.
- **WasmEdge:** viable; see point 4.

## Consequences

- **Pure Python only.** Posts cannot use C extension modules. FreeCAD's posts are pure Python.
- **Startup time.** python.wasm is compiled once per runtime (0.6 to 2.5 s; `share()` reuses
  it) and a fresh interpreter is started for every run, about 0.3 s per fixture stream on an
  Apple M-series laptop. Caching compiled code on disk (Wasmtime serialization) can cut the
  compile step later if it matters.
- **Build.** O2 pins Wasmtime 48.0.10 (an LTS line) as the official prebuilt C API archives,
  statically linked, one per platform, and CPython 3.15.2 for WASI (`python.wasm` plus its
  standard library) from the builds published by CPython's WASI maintainer
  (github.com/brettcannon/cpython-wasi-build), each by version and sha256, and registers both
  in `tools/deps_registry/registry.yaml`. If that build stops being published, CPython's own
  `Tools/wasm/wasi` script can produce it.
- **Licenses.** Wasmtime is `Apache-2.0 WITH LLVM-exception` and CPython is `PSF-2.0`; the
  founder approved both on 2026-12-14 and they are on the registry's approved list. The lawyer
  review (LIC1 checklist) should still confirm them before the first public release.
