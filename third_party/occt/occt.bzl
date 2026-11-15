# SPDX-License-Identifier: AGPL-3.0-or-later
# Copyright (C) 2026 The cam contributors
"""Build rules for Open CASCADE Technology (OCCT) toolkits. Used by occt.BUILD (package G2).

Contract:
  * One OCCT toolkit (TKernel, TKMath, ...) becomes one shared library: libTK<name>.so on
    Linux and macOS, TK<name>.dll plus import library on Windows. Downstream code only ever
    links the shared library (cc_import), never OCCT object files. This is the LGPL-2.1
    relinking requirement (build-plan/11); do not add a static variant.
  * OCCT includes headers by bare file name (<Standard.hxx>). Like OCCT's own CMake install
    step, every header of every toolkit is linked into one flat directory ("inc/") that is
    put on the include path as a system include, so OCCT warnings stay out of our code.
  * Toolkit dependencies are the TK* entries of OCCT's EXTERNLIB.cmake, minus toolkits we do
    not build (see occt.BUILD for the list and why).
"""

load("@rules_cc//cc:defs.bzl", "cc_binary", "cc_import", "cc_library")

_HDR_PATTERNS = ["*.hxx", "*.lxx", "*.gxx", "*.pxx", "*.h"]
_SRC_PATTERNS = ["*.cxx", "*.cpp", "*.c"]

_WINDOWS = "@platforms//os:windows"
_MACOS = "@platforms//os:macos"

# Mirrors adm/cmake/occt_defs_flags.cmake (warnings are silenced: this is third-party code).
OCCT_COPTS = select({
    _WINDOWS: ["/w", "/EHa", "/fp:precise", "/bigobj"],
    "//conditions:default": ["-w", "-fexceptions"],
})

OCCT_DEFINES = select({
    _WINDOWS: ["_CRT_SECURE_NO_WARNINGS", "_CRT_NONSTDC_NO_DEPRECATE", "NOMINMAX"],
    "//conditions:default": ["OCC_CONVERT_SIGNALS"],
})

# System libraries (OCCT's CSF_* variables, adm/cmake/occt_csf.cmake) for the toolkits we
# build: threads/dl on Linux, Win32 libraries on Windows, nothing extra on macOS.
OCCT_SYSTEM_LINKOPTS = select({
    _WINDOWS: ["advapi32.lib", "user32.lib", "gdi32.lib", "wsock32.lib", "psapi.lib"],
    _MACOS: [],
    "//conditions:default": ["-lpthread", "-ldl", "-lm"],
})

def _flat_headers_impl(ctx):
    links = []
    for f in ctx.files.srcs:
        out = ctx.actions.declare_file(ctx.attr.include_dir + "/" + f.basename)
        ctx.actions.symlink(output = out, target_file = f)
        links.append(out)
    return [DefaultInfo(files = depset(links))]

_flat_headers = rule(
    implementation = _flat_headers_impl,
    doc = "Links headers into one flat directory (<package>/<include_dir>/<basename>). Two " +
          "headers with the same basename fail the build (conflicting outputs).",
    attrs = {
        "srcs": attr.label_list(allow_files = True),
        "include_dir": attr.string(default = "inc"),
    },
)

def header_deps_public(header_deps):
    # Header-only toolkit deps of a public toolkit target: headers, no extra link.
    return [d + "_hdrs" for d in header_deps]

def occt_toolkit(name, module, packages, deps = [], header_deps = [], exclude = [], extra_hdrs = [], visibility = None):
    """Defines OCCT toolkit `name` as a shared library.

    Targets:
      <name>          cc_library: headers + the shared library (what consumers depend on).
      <name>_inc      the header symlinks (for bundles that re-export headers).
      <name>_hdrs     headers only (flat include directory <repo>/inc, built by <name>_inc).
      lib<name>.so    the shared library on Linux/macOS.
      <name>.dll      the shared library on Windows (with <name>_ifso, its import library).
      <name>_shared   whichever of the two applies to the target platform.

    Args:
      name: toolkit name as in OCCT (e.g. "TKernel").
      module: OCCT module directory under src/ (e.g. "FoundationClasses").
      packages: OCCT packages of the toolkit (PACKAGES.cmake, minus any we drop).
      deps: other toolkits this one links against (EXTERNLIB.cmake, TK* entries).
      header_deps: toolkits whose headers (only) this one includes. Upstream has a single
        include directory, so EXTERNLIB.cmake omits header-only uses; we must not.
      exclude: source-tree paths to leave out of the toolkit.
      extra_hdrs: headers that are not in the source tree (generated files).
      visibility: visibility of the public <name> target.
    """
    base = ["src/%s/%s/%s/" % (module, name, p) for p in packages]
    for b in base:
        # Fails loudly if a package is missing (renamed or moved in a new OCCT release).
        native.glob([b + "*"], allow_empty = False)
    hdrs = native.glob([b + p for b in base for p in _HDR_PATTERNS], exclude = exclude, allow_empty = True)
    srcs = native.glob([b + p for b in base for p in _SRC_PATTERNS], exclude = exclude, allow_empty = True)

    _flat_headers(
        name = name + "_inc",
        srcs = hdrs + extra_hdrs,
        visibility = visibility,
    )

    # Headers only. A real cc_library so Bazel writes a module map for it and layering_check
    # works for the adapter. All OCCT headers are textual (OCCT has .lxx/.gxx/.pxx inline
    # and template fragments that are not standalone headers, and cc_library hdrs rejects
    # those extensions). includes = ["inc"] becomes -isystem: OCCT warnings stay quiet.
    cc_library(
        name = name + "_hdrs",
        textual_hdrs = [name + "_inc"],
        includes = ["inc"],
        deps = [d + "_hdrs" for d in deps + header_deps],
        features = ["-parse_headers"],
        visibility = ["//visibility:private"],
    )

    # Object files of this toolkit; linked only into its own shared library.
    cc_library(
        name = name + "_objs",
        srcs = srcs,
        # The originals too: a few OCCT sources include siblings by relative path
        # ("../RWStepVisual/RWStepVisual_RWTemplate.pxx").
        textual_hdrs = hdrs,
        deps = [name + "_hdrs"] + deps,
        copts = OCCT_COPTS,
        local_defines = OCCT_DEFINES,
        # Upstream code: its includes follow OCCT's flat-directory model, not our deps.
        features = ["-layering_check", "-parse_headers"],
        alwayslink = True,
        linkstatic = True,
        visibility = ["//visibility:private"],
    )

    so = "lib%s.so" % name
    cc_binary(
        name = so,
        deps = [name + "_objs"],
        linkshared = True,
        linkopts = OCCT_SYSTEM_LINKOPTS + select({
            # Record a stable library name, and fail at link time on unresolved symbols
            # (a dropped package that something still needs must not slip through).
            _MACOS: ["-Wl,-install_name,@rpath/" + so],
            "//conditions:default": ["-Wl,-soname," + so, "-Wl,--no-undefined"],
        }),
        features = ["-layering_check"],
        target_compatible_with = select({
            _WINDOWS: ["@platforms//:incompatible"],
            "//conditions:default": [],
        }),
        visibility = ["//visibility:private"],
    )

    dll = name + ".dll"
    cc_binary(
        name = dll,
        deps = [name + "_objs"],
        linkshared = True,
        linkopts = OCCT_SYSTEM_LINKOPTS,
        features = ["-layering_check"],
        target_compatible_with = [_WINDOWS],
        visibility = ["//visibility:private"],
    )

    native.filegroup(
        name = name + "_ifso",
        srcs = [dll],
        output_group = "interface_library",
        target_compatible_with = [_WINDOWS],
        visibility = ["//visibility:private"],
    )

    cc_import(
        name = name + "_import",
        shared_library = select({
            _WINDOWS: dll,
            "//conditions:default": so,
        }),
        interface_library = select({
            _WINDOWS: name + "_ifso",
            "//conditions:default": None,
        }),
        visibility = ["//visibility:private"],
    )

    # The shared library file itself, for packaging and for `bazel build` to produce it.
    native.filegroup(
        name = name + "_shared",
        srcs = select({
            _WINDOWS: [dll],
            "//conditions:default": [so],
        }),
        visibility = visibility,
    )

    # What consumers depend on: the headers again (layering_check only honours headers of
    # direct deps, so they must be declared here, not just in <name>_hdrs) plus the shared
    # library.
    cc_library(
        name = name,
        textual_hdrs = [name + "_inc"],
        includes = ["inc"],
        deps = [name + "_import"] + deps + header_deps_public(header_deps),
        features = ["-parse_headers"],
        visibility = visibility,
    )
