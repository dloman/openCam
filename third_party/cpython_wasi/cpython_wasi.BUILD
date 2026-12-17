# SPDX-License-Identifier: AGPL-3.0-or-later
# Copyright (C) 2026 The cam contributors
# BUILD file applied to the CPython WASI build archive (see MODULE.bazel). Package O2.
# Contents: python.wasm (the interpreter compiled to WebAssembly), lib/python3.15 (pure-Python
# standard library), LICENSE. Nothing here is compiled; the files are runtime data for the
# Wasmtime post runtime, which mounts lib/ read-only inside the sandbox.

exports_files([
    "python.wasm",
    "LICENSE",
    # Marker file inside the standard library; the runtime mounts the directory two levels up.
    "lib/python3.15/os.py",
])

filegroup(
    name = "stdlib",
    srcs = glob(["lib/**"]),
    visibility = ["//visibility:public"],  # restricted by the aliases in //third_party/cpython_wasi
)

filegroup(
    name = "runtime",
    srcs = [
        "python.wasm",
        ":stdlib",
    ],
    visibility = ["//visibility:public"],  # restricted by the aliases in //third_party/cpython_wasi
)
