// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
//
// Load test of the hsim WebAssembly engine under Node.js (task A4): a synthetic program of
// HSIM_BENCH_MOTIONS motions (default 100000, app/web/load_test.js) through the app's own
// call, decode, path, timeline, retime and playback modules, timing each step. Manual target (it
// measures; it does not gate):
//   bazel test --config=wasm -c opt //tools/wasm:hsim_bench --test_output=streamed
// Wall-clock times are printed for people; nothing here feeds a result.
"use strict";

const assert = require("node:assert/strict");
const fs = require("node:fs");
const path = require("node:path");
const { pathToFileURL } = require("node:url");

const tmp = process.env.TEST_TMPDIR || fs.mkdtempSync(path.join(require("node:os").tmpdir(), "hsim-bench-"));
const modDir = path.join(tmp, "esm");
fs.mkdirSync(modDir, { recursive: true });
fs.writeFileSync(path.join(modDir, "package.json"), '{"type": "module"}\n');

const read = (p) => fs.readFileSync(p, "utf8");
const ms = (t0) => Math.round(performance.now() - t0);

async function main() {
  for (const f of ["result_model.js", "path_model.js", "machine_model.js", "playback.js", "hsim_call.js", "units.js", "load_test.js"]) {
    fs.copyFileSync(path.join("app/web", f), path.join(modDir, f));
  }
  fs.copyFileSync("tools/wasm/hsim_engine.js", path.join(modDir, "hsim_engine.js"));
  const imp = (f) => import(pathToFileURL(path.join(modDir, f)).href);
  const { default: createHsimEngine } = await imp("hsim_engine.js");
  const { decodeResult, applyRetime, headerProblem } = await imp("result_model.js");
  const { buildPath, stateAt } = await imp("path_model.js");
  const { createTimeline, sampleTimeline } = await imp("machine_model.js");
  const { createPlayback } = await imp("playback.js");
  const { callHsimRun, callHsimRetime } = await imp("hsim_call.js");
  const { largeProgram } = await imp("load_test.js");

  const n = Number(process.env.HSIM_BENCH_MOTIONS || 100000);
  const { text, motions } = largeProgram(n);
  const report = { motionsRequested: n, programLines: text.split("\n").length, programBytes: text.length };

  let t = performance.now();
  const mod = await createHsimEngine({ wasmBinary: fs.readFileSync("tools/wasm/hsim_engine.wasm") });
  report.engineLoadMs = ms(t);

  t = performance.now();
  const { json, data } = callHsimRun(mod, read("fixtures/hsim/machines/test_vmc.machine.json"),
    read("fixtures/hsim/jobs/vise_basic.job.json"), text, []);
  report.engineRunMs = ms(t);
  report.resultJsonBytes = json.length;
  report.resultBlobBytes = data.byteLength;
  report.wasmHeapBytes = mod.HEAPU8.length;

  t = performance.now();
  const header = JSON.parse(json);
  assert.equal(headerProblem(header), "");
  const result = decodeResult(header, data);
  report.parseDecodeMs = ms(t);
  report.status = header.status;
  report.motionCount = header.motionCount;
  report.simulatedMotions = header.simulatedMotions;
  report.issues = header.issues.length;
  report.cycleTimeSeconds = header.cycleTime && header.cycleTime.totalSeconds;
  assert.ok(header.motionCount >= motions - 5, `motions ${header.motionCount} < ${motions}`);

  t = performance.now();
  const p = buildPath(result);
  report.buildPathMs = ms(t);
  report.pathSegments = p.kinds.length;

  t = performance.now();
  const tl = createTimeline(result);
  report.timelineMs = ms(t);
  report.timelineSegments = tl.count;

  t = performance.now();
  const { json: rj, data: rd } = callHsimRetime(mod, 50, 100);
  const retime = decodeResult(JSON.parse(rj), rd);
  report.retimeEngineMs = ms(t);
  t = performance.now();
  const retimed = applyRetime(result, retime);
  report.applyRetimeMs = ms(t);
  report.cycleTimeRapid50Seconds = retimed.header.cycleTime.totalSeconds;

  // Frame cost: what the UI does per animation frame (path state + timeline sample), averaged.
  t = performance.now();
  const frames = 2000;
  for (let k = 0; k < frames; ++k) {
    const time = (k / frames) * p.total;
    stateAt(p, time);
    sampleTimeline(tl, time);
  }
  report.frameCostUs = Math.round(((performance.now() - t) / frames) * 1000);

  t = performance.now();
  const pb = createPlayback({ onFrame: () => {}, now: () => 0, schedule: () => 0 });
  pb.load(result, p);
  pb.stepForward();
  pb.jumpToLine(5000);
  report.playbackLoadMs = ms(t);

  console.log(JSON.stringify(report, null, 2));
}

main().catch((err) => {
  console.error(err);
  process.exit(1);
});
