# SPDX-License-Identifier: AGPL-3.0-or-later
# Copyright (C) 2026 The cam contributors
"""Module extension that fetches Wasmtime's prebuilt C API archives (package O2).

Use from MODULE.bazel:

    wasmtime = use_extension("//third_party/wasmtime:extensions.bzl", "wasmtime")
    use_repo(wasmtime, "wasmtime_linux_x86_64", "wasmtime_linux_aarch64", ...)

Wasmtime 48 is a long-term-support line. One archive per host platform; //third_party/wasmtime
selects the right one, so only that archive is downloaded. The archives hold the official
release build (static library + headers) from
https://github.com/bytecodealliance/wasmtime/releases. To bump: change the version and every
sha256 below, and the registry entry in tools/deps_registry/registry.yaml.
"""

load("@bazel_tools//tools/build_defs/repo:http.bzl", "http_archive")

WASMTIME_VERSION = "48.0.10"

# repository name -> (release platform suffix, archive extension, sha256)
WASMTIME_ARCHIVES = {
    "wasmtime_linux_x86_64": ("x86_64-linux", "tar.xz", "5fc9a0b8c825ae7e2730f41f6260ec38556236f28bcd34fbb9b76e15c9f56e27"),
    "wasmtime_linux_aarch64": ("aarch64-linux", "tar.xz", "7be1929dd01708212668696cf55b224b4c82bd562bc231596122563e2eb32a3d"),
    "wasmtime_macos_x86_64": ("x86_64-macos", "tar.xz", "3bd16df4a8beedb510e8b92a9a3063da8b4187a6ebbc4f363b25397d436ef232"),
    "wasmtime_macos_aarch64": ("aarch64-macos", "tar.xz", "868e59b586157b2497d5cd3004a588dde85c8542b4ff2366acc069a7da5d6927"),
    "wasmtime_windows_x86_64": ("x86_64-windows", "zip", "2c5cd1a231c0b6aee80ecc700d68946bca4afaa09b728f6f8c43db64207ae682"),
}

def wasmtime_repositories():
    for name, (platform, ext, sha256) in WASMTIME_ARCHIVES.items():
        prefix = "wasmtime-v%s-%s-c-api" % (WASMTIME_VERSION, platform)
        http_archive(
            name = name,
            urls = ["https://github.com/bytecodealliance/wasmtime/releases/download/v%s/%s.%s" % (WASMTIME_VERSION, prefix, ext)],
            sha256 = sha256,
            strip_prefix = prefix,
            build_file = Label("//third_party/wasmtime:wasmtime.BUILD"),
        )

def _wasmtime_impl(module_ctx):
    wasmtime_repositories()
    return module_ctx.extension_metadata(reproducible = True)

wasmtime = module_extension(
    implementation = _wasmtime_impl,
    doc = "Fetches the pinned Wasmtime C API archives as @wasmtime_<os>_<arch>.",
)
