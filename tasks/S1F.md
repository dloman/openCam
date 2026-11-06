# S1F: Finish Bazel setup

Lane: infra
Review level: light
Spec / contract: All spine BUILD files
Depends on: frozen ports, fakes, and fixtures only (no in-progress packages)
Owns: MODULE.bazel, .bazelrc, .bazelversion, .github/, toolchain config

## Goal

Install bazelisk, verify every version in MODULE.bazel, .bazelversion and the CI workflow against the Bazel Central Registry, and get `bazel test //...` green on Linux and Windows (MSVC or clang-cl). Configure Clang toolchains so `layering_check` is active. Make CI run the boundary and registry checks.

## Done when

- [ ] `bazel test //...` passes on Linux and Windows CI
- [ ] `layering_check` active on Linux (Clang)
- [ ] Deliberate boundary violation fails CI
- [ ] `tools/dev/smoke_build.sh` still passes
- [ ] `tools/checks/check_boundaries.py` and `check_registry.py` pass

## Out of scope

- Adding third-party libraries (G1, G2)
