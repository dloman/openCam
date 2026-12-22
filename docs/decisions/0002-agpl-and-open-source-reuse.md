# 0002 AGPL license and maximum open source reuse

Status: accepted. Date: 2026-11-07. Supersedes the "closed commercial" decision in the plan.

## Decision

1. The project is licensed **AGPL-3.0-or-later**, as a pure AGPL project: no CLA, no
   proprietary dual license. Contributions are accepted under the project license (the DCO
   sign-off requirement was dropped by the founder on 2026-12-22). Revenue comes from
   support, services, and hosting.
2. **Reuse as much quality open source code as possible.** Any code whose license can be
   combined with AGPL-3.0 may be linked, vendored, or ported (see the registry's approved and
   rejected lists).
3. **FreeCAD CAM is a code source and test reference, not a fork base.** Its C++ libraries
   (libadaptive, libarea) are vendored behind our ports; its operation logic and post-processor
   knowledge are ported into our engine with notices kept; its headless output stays an oracle.
   Reasons: FreeCAD's operations are bound to its document model, Qt UI, and CMake build; our
   architecture (Bazel, ports and adapters, deterministic C++ engine, Flutter shell) is kept.
4. **The dependency-isolation rule stays:** every external library behind our own port, for
   flexibility rather than licensing.
5. **LGPL replacement is no longer required.** Libraries are replaced only when quality or
   performance demands it, still verified against the original.

## Consequences

- GPL-2.0-only code (some older CAM and controller projects) cannot be used; each project's
  exact license must be checked before reuse.
- If the software is offered as a hosted service, users of the service are entitled to its
  source (AGPL section 13).
- A lawyer should review the license choice and the compatibility list before the first public
  release (this record is engineering guidance, not legal advice).
