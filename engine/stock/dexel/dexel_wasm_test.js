// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
//
// Runs the Emscripten build of the V12 dexel stock tests under Node.js and fails unless every
// case passes. The suite includes DexelDeterminism.*Hash, whose expected values were produced
// by the native build: passing here means the wasm stock is byte-identical to native. Run by
// `bazel test --config=wasm //engine/stock/dexel:dexel_wasm_test`; the working directory is the
// runfiles root.
"use strict";

const { spawnSync } = require("node:child_process");
const path = require("node:path");

const script = path.resolve("engine/stock/dexel/dexel_wasm_main.js");
const r = spawnSync(process.execPath, [script], { encoding: "utf8" });
process.stdout.write(r.stdout || "");
process.stderr.write(r.stderr || "");
const summary = /(\d+) tests, (\d+) failed/.exec(r.stdout || "");
if (r.status !== 0 || !summary || summary[2] !== "0" || Number(summary[1]) < 10 ||
    !/DexelDeterminism/.test(r.stdout || "")) {
  console.log(`FAIL: exit status ${r.status}, summary ${summary ? summary[0] : "missing"}`);
  process.exit(1);
}
console.log("PASS: " + summary[0]);
