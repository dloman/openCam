# SPDX-License-Identifier: AGPL-3.0-or-later
# Copyright (C) 2026 The cam contributors
# BUILD file applied to the Clipper2 source archive (see MODULE.bazel). Package G1.
# Only the polygon engine and offsetter are built; triangulation and the DLL export layer are
# not used by the adapter.
cc_library(
    name = "clipper2",
    srcs = [
        "CPP/Clipper2Lib/src/clipper.engine.cpp",
        "CPP/Clipper2Lib/src/clipper.offset.cpp",
        "CPP/Clipper2Lib/src/clipper.rectclip.cpp",
    ],
    hdrs = glob(["CPP/Clipper2Lib/include/clipper2/*.h"]),
    includes = ["CPP/Clipper2Lib/include"],
    visibility = ["//visibility:public"],  # restricted by the alias in //third_party/clipper2
)

exports_files(["LICENSE"])
