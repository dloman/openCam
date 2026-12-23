# SPDX-License-Identifier: AGPL-3.0-or-later
# Copyright (C) 2026 The cam contributors
# BUILD file applied to the FCL 0.7.0 source archive (see MODULE.bazel). Task V4 / RFC 0008.
#
# Differences from the upstream CMake build and from the BCR `fcl` module:
#   - no octomap: FCL_HAVE_OCTOMAP is 0 and src/geometry/octree is not built (the BCR module
#     always links octomap, which the CollisionWorld adapter does not use);
#   - no SSE, no profiling; static library with default visibility (FCL_STATIC_DEFINE);
#   - add_assert_include.patch (from the BCR module) adds a missing #include <cassert>;
#   - CCD_STATIC_DEFINE and an empty FCL_DEPRECATED so MSVC builds it.
load("@rules_cc//cc:defs.bzl", "cc_library")

genrule(
    name = "config_h",
    srcs = ["include/fcl/config.h.in"],
    outs = ["include/fcl/config.h"],
    cmd = "sed -e 's/@GENERATED_FILE_MARKER@/GENERATED FILE DO NOT EDIT/' " +
          "-e 's/@FCL_VERSION@/0.7.0/' -e 's/@FCL_MAJOR_VERSION@/0/' " +
          "-e 's/@FCL_MINOR_VERSION@/7/' -e 's/@FCL_PATCH_VERSION@/0/' " +
          "-e 's/^#cmakedefine01 \\([A-Z_]*\\)/#define \\1 0/' $< > $@",
)

genrule(
    name = "export_h",
    outs = ["include/fcl/export.h"],
    # FCL_DEPRECATED is empty: the GCC attribute breaks MSVC, and a standard [[deprecated]] is not
    # allowed where FCL puts it (typedef FCL_DEPRECATED double ...). Warnings are off (-w) anyway.
    cmd = "printf '%s\\n' '#ifndef FCL_EXPORT_H' '#define FCL_EXPORT_H' '#define FCL_EXPORT' " +
          "'#define FCL_NO_EXPORT' '#define FCL_DEPRECATED' " +
          "'#define FCL_DEPRECATED_EXPORT FCL_DEPRECATED' '#define FCL_DEPRECATED_NO_EXPORT FCL_DEPRECATED' " +
          "'#endif' > $@",
)

cc_library(
    name = "fcl",
    srcs = glob(
        ["src/**/*.cpp"],
        exclude = ["src/geometry/octree/**"],
    ),
    hdrs = glob(["include/fcl/**/*.h"]) + [
        "include/fcl/config.h",
        "include/fcl/export.h",
    ],
    # Optimised even in fastbuild: Eigen at -O0 makes distance queries tens of times slower.
    copts = [
        "-w",
        "-O2",
    ],
    # libccd is linked statically: without this its headers declare every function
    # __declspec(dllimport) on Windows and the link fails (unresolved __imp_ccd...).
    # No effect on other platforms. Propagated, as FCL's headers include libccd's.
    defines = ["CCD_STATIC_DEFINE"],
    # FCL throws C++ exceptions: Emscripten builds need wasm exception handling (ignored by
    # native toolchains).
    features = ["wasm_exceptions"],
    includes = ["include"],
    visibility = ["//visibility:public"],  # restricted by the alias in //third_party/fcl
    deps = [
        "@@//third_party/ccd",
        "@@//third_party/eigen",
    ],
)

exports_files(["LICENSE"])
