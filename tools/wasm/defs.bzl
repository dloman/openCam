# SPDX-License-Identifier: AGPL-3.0-or-later
# Copyright (C) 2026 The cam contributors
"""Rules for the hsim WebAssembly build (task A4).

hsim_site: lays out a servable static folder <name>/ from files and destination directories.
node_test: runs a JavaScript test file with the hermetic Node.js toolchain (rules_nodejs).
"""

def _hsim_site_impl(ctx):
    outs = []
    seen = {}
    for target, dest in ctx.attr.files.items():
        for f in target.files.to_list():
            path = (dest + "/" if dest else "") + f.basename
            if path in seen:
                fail("hsim_site: two files map to " + path)
            seen[path] = True
            out = ctx.actions.declare_file(ctx.label.name + "/" + path)
            ctx.actions.symlink(output = out, target_file = f)
            outs.append(out)
    return [DefaultInfo(files = depset(outs), runfiles = ctx.runfiles(files = outs))]

hsim_site = rule(
    implementation = _hsim_site_impl,
    doc = "Copies (symlinks) files into <name>/<dest>/<basename>. dest '' is the site root.",
    attrs = {
        "files": attr.label_keyed_string_dict(allow_files = True, mandatory = True),
    },
)

def _node_test_impl(ctx):
    node = ctx.toolchains["@rules_nodejs//nodejs:runtime_toolchain_type"].nodeinfo.node
    launcher = ctx.actions.declare_file(ctx.label.name + ".sh")
    ctx.actions.write(
        output = launcher,
        is_executable = True,
        content = "#!/usr/bin/env bash\nset -euo pipefail\nexec \"{node}\" \"{entry}\" \"$@\"\n".format(
            node = node.short_path,
            entry = ctx.file.entry.short_path,
        ),
    )
    runfiles = ctx.runfiles(files = [node, ctx.file.entry] + ctx.files.data)
    return [DefaultInfo(executable = launcher, runfiles = runfiles)]

node_test = rule(
    implementation = _node_test_impl,
    doc = "Runs `entry` with Node.js from the test's runfiles directory (Linux and macOS).",
    test = True,
    attrs = {
        "entry": attr.label(allow_single_file = [".js", ".mjs"], mandatory = True),
        "data": attr.label_list(allow_files = True),
    },
    toolchains = ["@rules_nodejs//nodejs:runtime_toolchain_type"],
)
