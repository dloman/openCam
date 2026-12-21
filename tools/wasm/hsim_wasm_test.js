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
  // The exact call sequence of app/web/worker.js (C API version 2, pointer arrays for subprograms).
  const { callHsimRun } = await importAsModule("app/web/hsim_call.js");

  const testMachine = read("fixtures/hsim/machines/test_vmc.machine.json");
  const shopMachine = read("fixtures/hsim/machines/shop_haas_vmc.machine.json");
  const viseJob = read("fixtures/hsim/jobs/vise_basic.job.json");
  const runRaw = (program, { machine = testMachine, job = viseJob, subprograms = [] } = {}) =>
    callHsimRun(mod, machine, job, program, subprograms);
  const run = (program, opts) => JSON.parse(runRaw(program, opts));
  // Replaces exactly one occurrence.
  const edit = (text, from, to) => {
    assert.equal(text.split(from).length, 2, "expected exactly one " + from);
    return text.replace(from, to);
  };
  const prerun = (r, kind) => r.issues.filter((i) => i.stage === "prerun" && i.kind === kind);

  const tests = [];
  const test = (name, fn) => tests.push([name, fn]);

  const contour = read("fixtures/gcode/haas_simple_contour.nc");

  test("api version", () => assert.equal(mod._hsim_api_version(), 2));

  test("fixture contour is verified with 17 motions (test machine, vise job)", () => {
    const r = run(contour);
    assert.equal(r.apiVersion, 2);
    assert.equal(r.status, "verified", JSON.stringify(r.issues));
    assert.equal(r.motionCount, 17);
    assert.equal(r.motions.length, 17);
    assert.deepEqual(r.issues, []);
    assert.equal(r.programNumber, "1001");
    assert.deepEqual(r.programs, [""]);
    assert.equal(r.setup.machineId, "test-vmc-synthetic");
    assert.deepEqual(r.setup.placeholders, []);
    assert.ok(r.motions.every((m) => m.length === 17 && m[16] === 0));
    // The backplot model draws every motion except the first XY rapid (Z not yet known) and the
    // G28 return, and playback reaches the last point.
    const p = buildPath(r);
    assert.ok(p.kinds.length > 15);
    const end = stateAt(p, Infinity);
    assert.deepEqual(end.tool.map((v) => Math.round(v * 1000) / 1000), [-10, 5, 25]);
  });

  test("single block visits every block in order, back and forward", () => {
    const r = run(contour);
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
    const r = run(read("fixtures/gcode/haas_peck_drill.nc"));
    assert.equal(r.status, "verified", JSON.stringify(r.issues));
  });

  test("placeholder shop machine: cannot verify, every placeholder listed", () => {
    const job = edit(viseJob, '"machine_id": "test-vmc-synthetic"', '"machine_id": "shop-haas-vmc"');
    const r = run(contour, { machine: shopMachine, job });
    assert.equal(r.status, "cannot verify");
    assert.match(r.summary, /^PLACEHOLDER machine file/);
    assert.ok(r.setup.placeholders.length > 0);
    const issues = prerun(r, "placeholder_data");
    assert.equal(issues.length, r.setup.placeholders.length);
    assert.ok(issues.every((i) => i.severity === "cannot_verify" && i.line === 0));
    assert.equal(prerun(r, "machine_mismatch").length, 0);
  });

  test("pre-run: missing tool is an error and the run cannot be verified", () => {
    const r = run("T9 M06\nG00 G90 G54 X10. Y10.\nG43 H09 Z5.\nG01 Z-1. F100.\nM30\n");
    assert.equal(r.status, "cannot verify");
    const t = prerun(r, "unknown_tool");
    assert.equal(t.length, 1);
    assert.equal(t[0].severity, "error");
    assert.equal(t[0].line, 1);
  });

  test("pre-run: H register not set", () => {
    const job = edit(viseJob, '"5": {"geometry": 60.0, "wear": 0.0},\n', "");
    const r = run("T5 M06\nG00 G90 G54 X50. Y30. S5000 M03\nG43 H05 Z25.\nG00 Z30.\nG28 G91 Z0.\nM30\n", { job });
    assert.equal(r.status, "cannot verify");
    const h = prerun(r, "missing_length_offset");
    assert.equal(h.length, 1);
    assert.equal(h[0].line, 3);
  });

  test("pre-run: work offset outside travel", () => {
    const job = edit(viseJob, '"G54": [-350.0, -200.0, -400.0]', '"G54": [-850.0, -200.0, -400.0]');
    const r = run(contour, { job });
    assert.equal(r.status, "cannot verify");
    const w = prerun(r, "work_offset_outside_travel");
    assert.equal(w.length, 1);
    assert.match(w[0].message, /G54 X-850 is outside X travel/);
  });

  test("unknown code: cannot verify, with its line", () => {
    const r = run("%\nO1\nT1 M06\nG187 X1.\nM30\n%\n");
    assert.equal(r.status, "cannot verify");
    assert.equal(r.issues.length, 1);
    assert.equal(r.issues[0].severity, "cannot_verify");
    assert.equal(r.issues[0].line, 4);
    assert.match(r.issues[0].message, /G187/);
  });

  test("rapid into stock: issues found on line 6", () => {
    const r = run("%\nO1\nT1 M06\nG00 G90 G54 X50. Y30. S5000 M03\nG43 H01 Z5.\nG00 Z-3.\nG00 Z25.\nM30\n%\n");
    assert.equal(r.status, "issues found");
    assert.equal(r.issues[0].kind, "rapid_into_stock");
    assert.equal(r.issues[0].line, 6);
  });

  test("subprogram files are passed through the pointer arrays", () => {
    const job = edit(viseJob, '"subprograms": []', '"subprograms": [{"number": 1000, "path": "O1000.nc"}]');
    const main = "%\nO1\nT1 M06\nG00 G90 G54 X50. Y30. S5000 M03\nG43 H01 Z25.\nM98 P1000\nG28 G91 Z0.\nG90\nM30\n%\n";
    const sub = "%\nO1000\nG00 Z5.\nG01 Z-1. F100.\nG00 Z25.\nM99\n%\n";
    const missing = run(main, { job });
    assert.equal(missing.status, "cannot verify");
    assert.ok(missing.issues.some((i) => i.kind === "subprogram_missing"));
    const r = run(main, { job, subprograms: [{ name: "O1000.nc", text: sub }] });
    assert.deepEqual(r.programs, ["", "O1000"]);
    assert.ok(r.motions.some((m) => m[16] === 1 && m[1] === 4)); // O1000 line 4: G01 Z-1.
    assert.equal(r.status, "cannot verify"); // length compensation is not tracked through calls yet
  });

  test("malformed or retired files: cannot verify", () => {
    assert.equal(run(contour, { job: '{"version":1}' }).status, "cannot verify");
    assert.equal(run(contour, { machine: "not json" }).status, "cannot verify");
  });

  test("deterministic output", () => assert.equal(runRaw(contour), runRaw(contour)));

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
