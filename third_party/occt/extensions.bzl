# SPDX-License-Identifier: AGPL-3.0-or-later
# Copyright (C) 2026 The cam contributors
"""Module extension that fetches the pinned Open CASCADE Technology sources (package G2).

Use from MODULE.bazel:

    occt = use_extension("//third_party/occt:extensions.bzl", "occt")
    use_repo(occt, "occt_src")

The archive is OCCT release 8.0.1 (tags V8.0.1 and V8_0_1 both point at the commit below),
fetched by commit so the download is immutable. The BUILD file applied to it is
//third_party/occt:occt.BUILD; patches/ holds source fixes not yet upstream. To bump: change
the commit, sha256, Standard_Version.hxx, the registry entry, drop patches upstream has taken,
and re-check the package lists in occt.BUILD against the new release.
"""

load("@bazel_tools//tools/build_defs/repo:http.bzl", "http_archive")

OCCT_VERSION = "8.0.1"
OCCT_COMMIT = "b8f597c677811d1f9f4d8a97f5ae2825c0353a42"
OCCT_SHA256 = "dba62b81078dd43cec23feba89432be301582341001edad1b93342ad8bda35ea"

def occt_repositories():
    http_archive(
        name = "occt_src",
        urls = ["https://github.com/Open-Cascade-SAS/OCCT/archive/%s.tar.gz" % OCCT_COMMIT],
        sha256 = OCCT_SHA256,
        strip_prefix = "OCCT-" + OCCT_COMMIT,
        build_file = Label("//third_party/occt:occt.BUILD"),
        # Fixes to OCCT sources, each meant for upstream; see the header of each patch.
        patches = [
            Label("//third_party/occt:patches/0001-NCollection_IncAllocator-include-mutex.patch"),
        ],
        patch_args = ["-p1"],
    )

def _occt_impl(module_ctx):
    occt_repositories()
    return module_ctx.extension_metadata(reproducible = True)

occt = module_extension(
    implementation = _occt_impl,
    doc = "Fetches the pinned OCCT source archive as @occt_src.",
)
