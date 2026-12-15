# SPDX-License-Identifier: AGPL-3.0-or-later
# Copyright (C) 2026 The cam contributors
# BUILD file applied to each Wasmtime C API archive (see extensions.bzl). Package O2.
# Links the full static library (not the "min" build: we need the compiler and WASI). The
# static archive is used on every platform, so nothing extra ships next to our binaries.

cc_library(
    name = "wasmtime",
    srcs = select({
        "@platforms//os:windows": ["lib/wasmtime.lib"],
        "//conditions:default": ["lib/libwasmtime.a"],
    }),
    hdrs = glob(["include/**/*.h"]),
    includes = ["include"],
    # Static linking: the C API headers default to dllimport on Windows unless these are empty.
    defines = [
        "WASM_API_EXTERN=",
        "WASI_API_EXTERN=",
    ],
    linkopts = select({
        "@platforms//os:windows": [
            "ws2_32.lib",
            "advapi32.lib",
            "userenv.lib",
            "ntdll.lib",
            "shell32.lib",
            "ole32.lib",
            "bcrypt.lib",
        ],
        "@platforms//os:macos": [],
        "//conditions:default": [
            "-lpthread",
            "-ldl",
            "-lm",
        ],
    }),
    visibility = ["//visibility:public"],  # restricted by the alias in //third_party/wasmtime
)

exports_files(["LICENSE"])
