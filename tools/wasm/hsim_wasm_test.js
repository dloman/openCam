// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
//
// Runs the WebAssembly hsim engine (the exact files the browser loads) under Node.js and checks
// the fail-closed status on the fixture programs. Run by `bazel test --config=wasm
// //tools/wasm:hsim_wasm_test`; the working directory is the runfiles root of the main repo.
"use strict";

const assert = require("node:assert/strict");
const fs = require("node:fs");
const path = require("node:path");
const { pathToFileURL } = require("node:url");

const tmp = process.env.TEST_TMPDIR || fs.mkdtempSync(path.join(require("node:os").tmpdir(), "hsim-"));

// The engine and web modules are ES modules with a .js extension; node loads them as modules
// from a folder whose package.json says "type": "module". Sibling imports keep working.
const modDir = path.join(tmp, "esm");
fs.mkdirSync(modDir, { recursive: true });
fs.writeFileSync(path.join(modDir, "package.json"), '{"type": "module"}\n');
async function importAsModule(file) {
  const copy = path.join(modDir, path.basename(file));
  fs.copyFileSync(file, copy);
  return import(pathToFileURL(copy).href);
}

const read = (p) => fs.readFileSync(p, "utf8");

async function main() {
  const { default: createHsimEngine } = await importAsModule("tools/wasm/hsim_engine.js");
  const mod = await createHsimEngine({ wasmBinary: fs.readFileSync("tools/wasm/hsim_engine.wasm") });
  const { buildPath, stateAt } = await importAsModule("app/web/path_model.js");
  const { createPlayback } = await importAsModule("app/web/playback.js");

  // Same call sequence as app/web/worker.js.
  const runRaw = (program, setup) => {
    const p = mod.stringToNewUTF8(program);
    const s = mod.stringToNewUTF8(setup);
    try {
      return mod.UTF8ToString(mod._hsim_run(p, s));
    } finally {
      mod._hsim_release();
      mod._free(p);
      mod._free(s);
    }
  };
  const run = (program, setup) => JSON.parse(runRaw(program, setup));

  const tests = [];
  const test = (name, fn) => tests.push([name, fn]);

  const contour = read("fixtures/gcode/haas_simple_contour.nc");
  const contourSetup = read("app/web/examples/haas_simple_contour.setup.json");
  const smallSetup = JSON.stringify({
    version: 1,
    workOffset: [0, 0, 0],
    stock: { min: [0, 0, -20], max: [100, 60, 0] },
    tools: [{ number: 1, shape: "flat", diameter: 10, fluteLength: 22, stickout: 35, holder: { diameter: 63.5, length: 60 } }],
  });

  test("api version", () => assert.equal(mod._hsim_api_version(), 1));

  test("fixture contour is verified with 17 motions", () => {
    const r = run(contour, contourSetup);
    assert.equal(r.status, "verified", JSON.stringify(r.issues));
    assert.equal(r.motionCount, 17);
    assert.equal(r.motions.length, 17);
    assert.deepEqual(r.issues, []);
    assert.equal(r.programNumber, "1001");
    // The backplot model draws every motion except the first XY rapid (Z not yet known) and the
    // G28 return, and playback reaches the last point.
    const p = buildPath(r);
    assert.ok(p.kinds.length > 15);
    const end = stateAt(p, Infinity);
    assert.deepEqual(end.tool.map((v) => Math.round(v * 1000) / 1000), [-10, 5, 25]);
  });

  test("single block visits every block in order, back and forward", () => {
    const r = run(contour, contourSetup);
    const frames = [];
    const pb = createPlayback({ onFrame: (f) => frames.push(f) });
    pb.load(r, buildPath(r));
    const lineNow = () => {
      const m = frames[frames.length - 1].motion;
      return m < 0 ? 0 : r.motions[m][1];
    };
    assert.equal(lineNow(), 0);
    const seen = [];
    for (let k = 0; k < 20; ++k) {
      pb.stepForward();
      seen.push(lineNow());
    }
    // Every line with motion, including the zero-duration ones (7: XY rapid at tool-change height,
    // 8: G43 from it, 24: G28), then it stays at the end.
    assert.deepEqual(seen, [7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 17, 18, 19, 20, 21, 22, 24, 24, 24, 24]);
    pb.stepBack();
    assert.equal(lineNow(), 22);
    pb.reset();
    assert.equal(lineNow(), 0);
    assert.equal(pb.jumpToLine(14), true);
    assert.equal(lineNow(), 14);
  });

  test("fixture peck drill is verified", () => {
    const r = run(read("fixtures/gcode/haas_peck_drill.nc"), read("app/web/examples/haas_peck_drill.setup.json"));
    assert.equal(r.status, "verified", JSON.stringify(r.issues));
  });

  test("unknown code: cannot verify, with its line", () => {
    const r = run("%\nO1\nT1 M06\nG187 X1.\nM30\n%\n", smallSetup);
    assert.equal(r.status, "cannot verify");
    assert.equal(r.issues.length, 1);
    assert.equal(r.issues[0].severity, "cannot_verify");
    assert.equal(r.issues[0].line, 4);
    assert.match(r.issues[0].message, /G187/);
  });

  test("rapid into stock: issues found on line 6", () => {
    const r = run("%\nO1\nT1 M06\nG00 G90 G54 X50. Y30. S5000 M03\nG43 H01 Z5.\nG00 Z-3.\nG00 Z25.\nM30\n%\n", smallSetup);
    assert.equal(r.status, "issues found");
    assert.equal(r.issues[0].kind, "rapid_into_stock");
    assert.equal(r.issues[0].line, 6);
  });

  test("malformed setup: cannot verify", () => {
    assert.equal(run(contour, "{\"version\":1}").status, "cannot verify");
    assert.equal(run(contour, "not json").status, "cannot verify");
  });

  test("deterministic output", () => assert.equal(runRaw(contour, contourSetup), runRaw(contour, contourSetup)));

  let failed = 0;
  for (const [name, fn] of tests) {
    try {
      fn();
      console.log("[ OK ] " + name);
    } catch (e) {
      failed++;
      console.log("[FAIL] " + name + "\n" + (e && e.stack ? e.stack : e));
    }
  }
  console.log(`${tests.length} tests, ${failed} failed`);
  process.exit(failed ? 1 : 0);
}

main().catch((e) => {
  console.error(e);
  process.exit(1);
});
