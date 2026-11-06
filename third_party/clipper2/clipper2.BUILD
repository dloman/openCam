# BUILD file applied to the Clipper2 source archive (see MODULE.bazel). Package G1.
cc_library(
    name = "clipper2",
    srcs = glob(["CPP/Clipper2Lib/src/*.cpp"]),
    hdrs = glob(["CPP/Clipper2Lib/include/clipper2/*.h"]),
    includes = ["CPP/Clipper2Lib/include"],
    visibility = ["//visibility:public"],  # restricted by the alias in //third_party/clipper2
)
