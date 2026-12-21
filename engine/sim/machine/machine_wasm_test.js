// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
//
// Runs the Emscripten build of the V4 machine-simulation tests (FCL linked) under Node.js and
// fails unless every case passes. Run by `bazel test --config=wasm
// //engine/sim/machine:machine_wasm_test`; the working directory is the runfiles root.
"use strict";

const { spawnSync } = require("node:child_process");
const path = require("node:path");

const script = path.resolve("engine/sim/machine/machine_wasm_main.js");
const r = spawnSync(process.execPath, [script], { encoding: "utf8" });
process.stdout.write(r.stdout || "");
process.stderr.write(r.stderr || "");
const summary = /(\d+) tests, (\d+) failed/.exec(r.stdout || "");
if (r.status !== 0 || !summary || summary[2] !== "0" || Number(summary[1]) < 10) {
  console.log(`FAIL: exit status ${r.status}, summary ${summary ? summary[0] : "missing"}`);
  process.exit(1);
}
console.log("PASS: " + summary[0]);
