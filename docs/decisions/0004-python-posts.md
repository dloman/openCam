# 0004 Post processors are written in Python

Status: accepted. Date: 2026-12-14. Decided by the founder (task H3).

## Problem

O2 needs a scripting language for post processors before the post runtime can be built. The
two candidates were Python (embedded CPython) and JavaScript (embedded QuickJS). The
`PostRuntime` port comment named QuickJS as the bootstrap backend.

## Decision

1. **Posts are Python.** O2 embeds CPython behind `PostRuntime`, in an adapter under
   `post/runtime/adapters/cpython`. JavaScript posts are not supported.
2. **FreeCAD's post processors are the starting point.** They are Python and LGPL-2.1-or-later,
   which combines with AGPL-3.0. O3 and later posts port them with their notices kept and
   `derived_from` recorded in the registry (decision 0002). Because FreeCAD posts call FreeCAD's
   own path objects, O2 provides a small compatibility layer so ported posts need as few edits as
   possible.
3. **Posts are trusted code, as in FreeCAD and LinuxCNC.** Embedded CPython cannot be sandboxed
   reliably inside our process, because audit hooks and restricted builtins are not a security
   boundary. The runtime still removes file, network and process access from what posts can
   reach and allows only an approved list of modules. That catches mistakes and keeps output
   deterministic, but it is not protection against a hostile post. Users should run only posts
   they trust. If untrusted posts must be supported later, they run in a separate, OS-sandboxed
   process behind the same port.

## Port change

Comment-only change to `engine/ports/post_runtime.h`: the backend line names CPython, and the
sandbox line states the guardrail described above. No signature changes, so no fake or
conformance suite changes.

## Alternatives considered

- **JavaScript (QuickJS):** small, easy to build, and truly sandboxed, but it gives up direct
  reuse of FreeCAD's posts and the language most machinists know. Rejected.

## Consequences

- O2 must build or fetch a pinned CPython for Linux and Windows under Bazel (for example the
  hermetic interpreter from rules_python) and register it in `tools/deps_registry/registry.yaml`
  (PSF-2.0).
- Determinism rules apply to posts: no wall clock, no unseeded randomness, no iteration over
  unordered containers into output, fixed number formatting.
