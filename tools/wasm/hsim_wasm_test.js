// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
//
// Runs the WebAssembly hsim engine (the exact files the browser loads) under Node.js and checks
// the fail-closed status, the V4 machine-simulation issues, and the binary result decoding (C API
// version 3) on the fixture programs, through the app's own modules. Run by `bazel test --config=wasm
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
  // Sibling imports: copy every module first, then import.
  for (const f of ["result_model.js", "path_model.js", "machine_model.js", "playback.js", "hsim_call.js", "units.js", "setup_editor.js", "offset_page.js"]) {
    fs.copyFileSync(path.join("app/web", f), path.join(modDir, f));
  }
  const imp = (f) => import(pathToFileURL(path.join(modDir, f)).href);
  const { decodeResult, meshOf, arrayOf, headerProblem, failureResult, applyRetime, timeMap, severityOf } =
    await imp("result_model.js");
  const units = await imp("units.js");
  const { buildPath, stateAt } = await imp("path_model.js");
  const { createTimeline, sampleTimeline, linkOffsets, jointMap, createMachinePaths, machinePathsUntil, MachinePathKind } =
    await imp("machine_model.js");
  const { createPlayback } = await imp("playback.js");
  // The exact call sequence of app/web/worker.js (C API version 3, pointer arrays for subprograms,
  // blob copied out of the wasm heap).
  const { callHsimRun, callHsimRetime, callHsimValidate, callHsimConvert } = await imp("hsim_call.js");
  const se = await imp("setup_editor.js");
  const op = await imp("offset_page.js");

  const testMachine = read("fixtures/hsim/machines/test_vmc.machine.json");
  const shopMachine = read("fixtures/hsim/machines/shop_haas_vmc.machine.json");
  const viseJob = read("fixtures/hsim/jobs/vise_basic.job.json");
  const runRaw = (program, { machine = testMachine, job = viseJob, subprograms = [], blockDeleteShown } = {}) =>
    callHsimRun(mod, machine, job, program, subprograms, { blockDeleteShown });
  // As app.js does: header check, then decode (throws on a bad blob).
  const run = (program, opts) => {
    const { json, data } = runRaw(program, opts);
    const header = JSON.parse(json);
    assert.equal(headerProblem(header), "");
    return decodeResult(header, data);
  };
  // Replaces exactly one occurrence.
  const edit = (text, from, to) => {
    assert.equal(text.split(from).length, 2, "expected exactly one " + from);
    return text.replace(from, to);
  };
  const prerun = (r, kind) => r.header.issues.filter((i) => i.stage === "prerun" && i.kind === kind);
  const round3 = (a) => Array.from(a, (v) => Math.round(v * 1000) / 1000);

  const tests = [];
  const test = (name, fn) => tests.push([name, fn]);

  const contour = read("fixtures/gcode/haas_simple_contour.nc");

  test("api version", () => assert.equal(mod._hsim_api_version(), 3));


  test("clean run: fixture contour is verified with motions, timeline and meshes", () => {
    const r = run(contour);
    const h = r.header;
    assert.equal(h.apiVersion, 3);
    assert.equal(h.status, "verified", JSON.stringify(h.issues));
    assert.equal(h.engineStatus, "verified");
    assert.equal(h.motionCount, 17);
    assert.equal(h.simulatedMotions, 17);
    assert.deepEqual(h.issues, []);
    assert.equal(h.programNumber, "1001");
    assert.deepEqual(h.programs, [""]);
    assert.equal(h.setup.machineId, "test-vmc-synthetic");
    assert.equal(arrayOf(r, "motion/line", Int32Array).length, 17);
    assert.ok(arrayOf(r, "motion/program", Int32Array).every((p) => p === 0));
    // The backplot draws every motion except the first XY rapid (Z not yet known) and the G28
    // return; playback reaches the last point (work coordinates).
    const p = buildPath(r);
    assert.equal(p.frame, "workpiece");
    assert.ok(p.kinds.length > 15);
    const end = stateAt(p, Infinity);
    assert.deepEqual(round3(end.toolWcs), [-10, 5, 25]);
    // Machine timeline: plunge at machine Z -2 - 400 + 95; Z ends at machine home (G28).
    const tl = createTimeline(r);
    assert.ok(tl.count > 17);
    const plunge = p.motionEnd[3];
    assert.deepEqual(round3(sampleTimeline(tl, plunge).joints), [-365, -205, -307]);
    assert.equal(sampleTimeline(tl, p.total).joints[2], 0);
    assert.equal(sampleTimeline(tl, plunge).tool, 1);
    // The chain: the table (X) rides on the saddle (Y); the head carries Z.
    const offs = linkOffsets(h.machine.links, jointMap([-365, -205, -307]));
    assert.deepEqual(offs.get("saddle"), [0, 205, 0]);
    assert.deepEqual(offs.get("table"), [365, 205, 0]);
    assert.deepEqual(offs.get("head"), [0, 0, -307]);
    // Meshes decode and index inside their vertices.
    const nose = h.bodies.find((b) => b.name === "spindle_nose");
    assert.equal(nose.link, "head");
    assert.ok(meshOf(r, nose.mesh).indices.length > 0);
    assert.ok(h.bodies.some((b) => b.kind === "fixture" && b.name === "fixed jaw" && meshOf(r, b.mesh)));
    const t1 = h.tools.find((t) => t.number === 1);
    assert.deepEqual(t1.parts.map((x) => x.part), ["flutes", "shank", "holder"]);
    const flutes = meshOf(r, t1.parts[0].mesh).positions;
    let lowest = Infinity;
    for (let k = 2; k < flutes.length; k += 3) lowest = Math.min(lowest, flutes[k]);
    assert.ok(Math.abs(lowest + 95) < 1e-4); // tip hangs 95 mm (gauge length) below the gauge point
    assert.deepEqual(h.stockSnapshots.map((s) => s.reason), ["initial", "end of program"]);
    assert.ok(h.stockSnapshots.every((s) => meshOf(r, s.mesh)));
    assert.equal(h.toolChanges.length, 1);
    // The test machine file gives "timing": the tool-change time is its value, not a placeholder.
    assert.ok(h.timing.totalSeconds > 0 && h.timing.toolChangeSecondsIsPlaceholder === false);
  });

  test("single block visits every block in order, back and forward", () => {
    const r = run(contour);
    const line = arrayOf(r, "motion/line", Int32Array);
    const frames = [];
    const pb = createPlayback({ onFrame: (f) => frames.push(f), now: () => 0, schedule: () => 0 });
    pb.load(r, buildPath(r));
    const lineNow = () => {
      const m = frames[frames.length - 1].motion;
      return m < 0 ? 0 : line[m];
    };
    assert.equal(lineNow(), 0);
    const seen = [];
    for (let k = 0; k < 20; ++k) {
      pb.stepForward();
      seen.push(lineNow());
    }
    assert.deepEqual(seen, [7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 17, 18, 19, 20, 21, 22, 24, 24, 24, 24]);
    pb.stepBack();
    assert.equal(lineNow(), 22);
    pb.reset();
    assert.equal(lineNow(), 0);
    assert.equal(pb.jumpToLine(14), true);
    assert.equal(lineNow(), 14);
    pb.seekTime(pb.total / 2);
    assert.ok(frames[frames.length - 1].motion >= 0);
  });

  test("fixture peck drill is verified", () => {
    const r = run(read("fixtures/gcode/haas_peck_drill.nc"));
    assert.equal(r.header.status, "verified", JSON.stringify(r.header.issues));
  });

  test("fault run: rapid into the vise jaw is a fixture contact with line, bodies and position", () => {
    const r = run(read("app/web/examples/hsim_fixture_crash.nc"));
    const h = r.header;
    assert.equal(h.status, "issues found");
    const c = h.issues.find((i) => i.kind === "fixture_contact");
    assert.ok(c, JSON.stringify(h.issues));
    assert.equal(c.severity, "error");
    assert.equal(c.line, 10); // G00 X-20.
    assert.deepEqual(c.bodies, ["flutes", "fixed jaw"]);
    // Revision 2: the marker sits at V4's contact point on the jaw (face X-30), not at the tool tip.
    assert.equal(c.positionKind, "contact");
    assert.deepEqual(round3(c.positionWcs), [-30, -10, -8]);
    assert.deepEqual(round3(c.contact.work), [-30, -10, -8]);
    assert.ok(c.position.every(Number.isFinite) && c.movingPosition.every(Number.isFinite));
    const p = buildPath(r);
    assert.ok(c.time > p.motionStart[c.motion] && c.time < p.motionEnd[c.motion]);
    // The machine pose at that time is the contact position from the engine.
    const j = sampleTimeline(createTimeline(r), c.time).joints;
    assert.ok(Math.abs(j[0] - c.axes.X) < 1e-3 && Math.abs(j[1] - c.axes.Y) < 1e-3 && Math.abs(j[2] - c.axes.Z) < 1e-3);
  });

  test("fault run: missing G43 drives the holder into the stock", () => {
    const r = run(read("app/web/examples/hsim_missing_g43.nc"));
    assert.equal(r.header.status, "issues found");
    assert.ok(r.header.issues.some((i) => i.kind === "holder_contact" && i.line === 9 && i.severity === "error"));
  });

  test("cannot-verify run: unknown code, with its line", () => {
    const r = run(read("app/web/examples/hsim_unknown_code.nc"));
    assert.equal(r.header.status, "cannot verify");
    assert.equal(r.header.issues.length, 1);
    assert.equal(r.header.issues[0].severity, "cannot_verify");
    assert.equal(r.header.issues[0].line, 9);
    assert.match(r.header.issues[0].message, /G150/);
    assert.equal(r.header.engineStatus, "not_run");
  });

  test("cannot-verify run: motion before any tool change", () => {
    const r = run("G00 G90 G54 X50. Y30.\nM30\n");
    assert.equal(r.header.status, "cannot verify");
    const i = r.header.issues.find((x) => x.severity === "cannot_verify");
    assert.equal(i.line, 1);
    assert.match(i.message, /no tool is known/);
  });

  test("placeholder shop machine: cannot verify, every placeholder listed", () => {
    const job = edit(viseJob, '"machine_id": "test-vmc-synthetic"', '"machine_id": "shop-haas-vmc"');
    const r = run(contour, { machine: shopMachine, job });
    assert.equal(r.header.status, "cannot verify");
    assert.match(r.header.summary, /^PLACEHOLDER machine file/);
    assert.ok(r.header.setup.placeholders.length > 0);
    const issues = prerun(r, "placeholder_data");
    assert.equal(issues.length, r.header.setup.placeholders.length);
    assert.ok(issues.every((i) => i.severity === "cannot_verify" && i.line === 0));
    assert.equal(prerun(r, "machine_mismatch").length, 0);
  });

  test("pre-run: missing tool is an error and the run cannot be verified", () => {
    const r = run("T9 M06\nG00 G90 G54 X10. Y10.\nG43 H09 Z5.\nG01 Z-1. F100.\nM30\n");
    assert.equal(r.header.status, "cannot verify");
    const t = prerun(r, "unknown_tool");
    assert.equal(t.length, 1);
    assert.equal(t[0].severity, "error");
    assert.equal(t[0].line, 1);
  });

  test("pre-run: work offset outside travel", () => {
    const job = edit(viseJob, '"G54": [-350.0, -200.0, -400.0]', '"G54": [-850.0, -200.0, -400.0]');
    const r = run(contour, { job });
    assert.equal(r.header.status, "cannot verify");
    const w = prerun(r, "work_offset_outside_travel");
    assert.equal(w.length, 1);
    assert.match(w[0].message, /G54 X-850 is outside X travel/);
  });

  test("subprogram files are passed through the pointer arrays", () => {
    const job = edit(viseJob, '"subprograms": []', '"subprograms": [{"number": 1000, "path": "O1000.nc"}]');
    const main = "%\nO1\nT1 M06\nG00 G90 G54 X50. Y30. S5000 M03\nG43 H01 Z25.\nM98 P1000\nG28 G91 Z0.\nG90\nM30\n%\n";
    const sub = "%\nO1000\nG00 Z5.\nG01 Z-1. F100.\nG00 Z25.\nM99\n%\n";
    const missing = run(main, { job });
    assert.equal(missing.header.status, "cannot verify");
    assert.ok(missing.header.issues.some((i) => i.kind === "subprogram_missing"));
    const r = run(main, { job, subprograms: [{ name: "O1000.nc", text: sub }] });
    assert.deepEqual(r.header.programs, ["", "O1000"]);
    const prog = arrayOf(r, "motion/program", Int32Array);
    const line = arrayOf(r, "motion/line", Int32Array);
    assert.ok(prog.some((p, k) => p === 1 && line[k] === 4)); // O1000 line 4: G01 Z-1.
    assert.equal(r.header.status, "verified", JSON.stringify(r.header.issues));
  });

  test("malformed or retired files: cannot verify", () => {
    assert.equal(run(contour, { job: '{"version":1}' }).header.status, "cannot verify");
    assert.equal(run(contour, { machine: "not json" }).header.status, "cannot verify");
  });

  test("decoder refuses a blob that does not match its table", () => {
    const { json, data } = runRaw(contour);
    const header = JSON.parse(json);
    assert.throws(() => decodeResult(header, data.slice(0, data.byteLength - 8)), /blob is/);
    const bad = JSON.parse(json);
    bad.binary.arrays[1].offset += 4; // misaligned
    assert.throws(() => decodeResult(bad, data), /misaligned|bad offset/);
    const past = JSON.parse(json);
    past.binary.arrays[past.binary.arrays.length - 1].length += 1000;
    assert.throws(() => decodeResult(past, data), /past the end/);
    assert.notEqual(headerProblem({ ...header, apiVersion: 2 }), "");
    assert.notEqual(headerProblem({ ...header, status: "ok" }), "");
    assert.equal(failureResult("x").header.status, "cannot verify");
    // A cancelled check (the UI terminates the worker) is "cannot verify", never verified.
    const cancelled = failureResult("check cancelled: the program was not verified", "cancelled");
    assert.equal(cancelled.header.status, "cannot verify");
    assert.equal(cancelled.header.issues[0].kind, "cancelled");
    assert.equal(cancelled.header.issues[0].severity, "cannot_verify");
  });

  test("deterministic output (JSON and blob)", () => {
    const a = runRaw(contour);
    const b = runRaw(contour);
    assert.equal(a.json, b.json);
    assert.deepEqual(new Uint8Array(a.data), new Uint8Array(b.data));
  });

  // ---- Revision 1: cycle time, retime, setup panel, notes, progress, units ----

  test("api revision 4 and the V8 cycle time drive the playback clock", () => {
    assert.equal(mod._hsim_api_revision(), 4);
    const r = run(contour);
    const h = r.header;
    assert.equal(h.apiRevision, 4);
    assert.equal(h.cycleTime.available, true);
    assert.equal(h.timing.v8, true);
    const b = h.cycleTime.breakdown;
    assert.ok(Math.abs(b.cutting + b.rapid + b.toolChange + b.dwell + b.other - h.cycleTime.totalSeconds) < 1e-9);
    // The machine file's timing is read (not stubs); the settings it has no keys for are listed.
    assert.ok(!h.cycleTime.stubsUsed.some((x) => x.field === "tool_change_seconds"));
    assert.ok(h.cycleTime.stubsUsed.some((x) => x.field === "setting_85_max_corner_rounding"));
    assert.equal(h.cycleTime.breakdown.toolChange, 4.2);
    assert.deepEqual(h.cycleTime.perTool.map((t) => t.tool), [1]);
    const p = buildPath(r);
    assert.ok(Math.abs(p.total - h.cycleTime.totalSeconds) < 1e-9);
  });

  test("retime: overrides re-estimate without a new run and remap every time", () => {
    const r = run(contour);
    const same = callHsimRetime(mod, 100, 100);
    const sr = decodeResult(JSON.parse(same.json), same.data);
    assert.equal(sr.header.ok, true);
    const identity = applyRetime(r, sr);
    assert.deepEqual(Array.from(arrayOf(identity, "timeline/t0", Float64Array)), Array.from(arrayOf(r, "timeline/t0", Float64Array)));
    const slow = callHsimRetime(mod, 25, 50);
    const rr = decodeResult(JSON.parse(slow.json), slow.data);
    assert.equal(rr.header.cycleTime.rapidOverride, 0.25);
    assert.equal(rr.header.cycleTime.feedOverride, 0.5);
    const next = applyRetime(r, rr);
    assert.ok(next.header.cycleTime.totalSeconds > r.header.cycleTime.totalSeconds);
    assert.equal(next.header.status, r.header.status); // an estimate never changes the verdict
    assert.deepEqual(next.header.issues.length, r.header.issues.length);
    // Timeline stays ordered and inside the new total; tool change stays at 0 (before motion 0).
    const t0 = arrayOf(next, "timeline/t0", Float64Array);
    const t1 = arrayOf(next, "timeline/t1", Float64Array);
    for (let k = 0; k < t0.length; ++k) {
      assert.ok(t1[k] >= t0[k] - 1e-12);
      if (k) assert.ok(t0[k] >= t1[k - 1] - 1e-9);
    }
    assert.ok(t1[t1.length - 1] <= next.header.cycleTime.totalSeconds + 1e-9);
    assert.equal(next.header.toolChanges[0].time, 0);
    const p = buildPath(next);
    assert.ok(Math.abs(p.total - next.header.cycleTime.totalSeconds) < 1e-9);
    // The machine still reaches the plunge point at the plunge's (new) end.
    assert.deepEqual(round3(sampleTimeline(createTimeline(next), p.motionEnd[3]).joints), [-365, -205, -307]);
    // Refused overrides and a mismatched retime are refused by the decoder side too.
    const bad = callHsimRetime(mod, 0, 100);
    const br = decodeResult(JSON.parse(bad.json), bad.data);
    assert.equal(br.header.ok, false);
    assert.throws(() => applyRetime(r, br), /retime/);
    const other = run("T1 M06\nG00 G90 G54 X50. Y30. S5000 M03\nG43 H01 Z25.\nG00 Z30.\nG28 G91 Z0.\nM30\n");
    assert.throws(() => applyRetime(other, rr), /motion counts/);
  });

  test("issue times follow a retime", () => {
    const r = run(read("app/web/examples/hsim_fixture_crash.nc"));
    const c0 = r.header.issues.find((i) => i.kind === "fixture_contact");
    const x = callHsimRetime(mod, 5, 100);
    const next = applyRetime(r, decodeResult(JSON.parse(x.json), x.data));
    const c1 = next.header.issues.find((i) => i.kind === "fixture_contact");
    const p = buildPath(next);
    assert.ok(c1.time > c0.time); // rapids at 5 %: later
    assert.ok(c1.time >= p.motionStart[c1.motion] - 1e-9 && c1.time <= p.motionEnd[c1.motion] + 1e-9);
  });

  // ---- Revision 2: V4's swept paths, ghost paths, offset changes, G53 ----

  const machinePathsProgram =
    "T1 M06\nG00 G90 G54 X50. Y30. S5000 M03\nG43 H01 Z25.\nG00 X60. Y40. Z30.\nG52 X10.\nG00 X50. Y30.\n" +
    "G52 X0.\nG53 G49 Z0.\nT2 M06\nM30\n";

  test("machine timeline and ghost paths are V4's swept paths", () => {
    const r = run(machinePathsProgram);
    const h = r.header;
    assert.equal(h.motionCount, 5);
    assert.equal(h.simulatedMotions, 5);
    const tl = createTimeline(r);
    const p = buildPath(r);
    // End of motion 2: machine X 60 - 350, Y 40 - 200, Z 30 - 400 + 95.
    assert.deepEqual(round3(sampleTimeline(tl, p.motionEnd[2]).joints), [-290, -160, -275]);
    // G53 G49 Z0.: timeline kind 6 ends at machine Z 0.
    const s = sampleTimeline(tl, p.motionEnd[4]);
    assert.equal(s.joints[2], 0);
    assert.ok(Array.from(tl.kind).includes(6));
    const mp = createMachinePaths(r);
    assert.ok(mp.count > 0);
    const kinds = Array.from(mp.kind);
    assert.ok(kinds.includes(MachinePathKind.ALTERNATE) && kinds.includes(MachinePathKind.MACHINE_COORDINATES));
    // Drawn as a prefix in time: none before motion 2 starts, all at the end.
    assert.equal(machinePathsUntil(mp, p.motionStart[2] - 1e-6), 0);
    assert.equal(machinePathsUntil(mp, p.total), mp.count);
    // Malformed arrays are not drawn (display fails closed).
    const broken = { header: r.header, arrays: new Map(r.arrays) };
    broken.arrays.set("machinePath/kind", new Uint8Array(1));
    assert.equal(createMachinePaths(broken).count, 0);
    // Offset changes and G53 data for the program view and the readout.
    assert.deepEqual(h.offsetChanges.map((c) => [c.kind, c.line, c.target, c.motionIndex]), [
      ["local_shift", 5, "G52", 3],
      ["local_shift", 7, "G52", 4],
    ]);
    assert.deepEqual(h.offsetChanges[0].xyz, [10, 0, 0]);
    const flags = arrayOf(r, "motion/flags", Uint8Array);
    const mto = arrayOf(r, "motion/machineTo");
    assert.ok(flags[4] & 16 && !(flags[3] & 16));
    assert.equal(mto[14], 0);
    assert.ok(Number.isNaN(mto[12]));
    assert.equal(arrayOf(r, "motion/localShift")[9], 10);
    assert.deepEqual(Array.from(arrayOf(r, "motion/hRegister", Int32Array)), [-1, 1, 1, 1, -1]);
    // Retime keeps the ghost times sorted and mapped.
    const x = callHsimRetime(mod, 25, 100);
    const next = applyRetime(r, decodeResult(JSON.parse(x.json), x.data));
    const t0 = arrayOf(next, "machinePath/t0", Float64Array);
    for (let k = 1; k < t0.length; ++k) assert.ok(t0[k] >= t0[k - 1]);
    assert.equal(createMachinePaths(next).count, mp.count);
  });

  test("timeMap: linear inside motions, shifted across gaps, monotone", () => {
    const f = timeMap([0, 10], [5, 12], [0, 20], [10, 24], 15, 27);
    assert.equal(f(0), 0);
    assert.equal(f(2.5), 5);
    assert.equal(f(5), 10);
    assert.equal(f(7.5), 15); // gap 5..10 -> 10..20
    assert.equal(f(11), 22);
    assert.equal(f(13.5), 25.5); // tail gap 12..15 -> 24..27
    let prev = -1;
    for (let t = 0; t <= 15; t += 0.25) {
      assert.ok(f(t) >= prev);
      prev = f(t);
    }
    assert.throws(() => timeMap([0], [1, 2], [0], [1], 1, 1));
  });

  test("interpreter note is info and keeps verified; severityOf fails closed", () => {
    const prog = edit(contour, "G90 G17 G40 G49 G80 G21\n", "G90 G17 G40 G49 G80 G21\nG187 P1\n");
    const r = run(prog);
    assert.equal(r.header.status, "verified", JSON.stringify(r.header.issues));
    assert.equal(r.header.issues.length, 1);
    assert.equal(r.header.issues[0].severity, "info");
    assert.equal(r.header.issues[0].kind, "interpreter_note");
    assert.equal(severityOf(r.header.issues[0]), "info");
    assert.equal(severityOf({ severity: "bogus" }), "cannot_verify");
    assert.equal(severityOf({}), "cannot_verify");
    const cv = run("%\nO1\nG187 P1\nT1 M06\nG150 X1.\nM30\n%\n");
    assert.equal(cv.header.status, "cannot verify");
  });

  test("setup panel data: inch template on the shop machine", () => {
    const r = run(contour, { machine: shopMachine, job: read("fixtures/hsim/jobs/shop_template.job.json") });
    const s = r.header.setup;
    assert.equal(r.header.status, "cannot verify");
    assert.equal(s.controlUnits, "inch");
    assert.equal(s.lengthReference.kind, "reference_tool");
    assert.equal(s.lengthReference.referenceTool, 1);
    assert.ok(Math.abs(s.lengthReference.referenceGaugeLength - 152.4) < 1e-9);
    assert.ok(s.jobPlaceholders.length >= 10);
    assert.ok(s.machinePlaceholders.length > 0);
    const t2 = s.toolTable.find((t) => t.number === 2);
    assert.equal(t2.lengthMismatch, false);
    // Shown in inch as the control shows them.
    assert.equal(units.lengthText(s.lengthReference.referenceGaugeLength, "inch"), "6.0000");
    assert.equal(units.lengthText(t2.impliedLength, "inch"), "4.0000");
    assert.equal(units.lengthText(s.lengthCheckTolerance, "inch"), "0.0020");
    assert.equal(units.jobUnitsOf(read("fixtures/hsim/jobs/shop_template.job.json")), "inch");
    assert.equal(units.defaultSystem(units.jobUnitsOf(viseJob), "mm"), "mm");
    assert.equal(units.defaultSystem("mm", "inch"), "inch");
  });

  test("units: conversions and formats at the UI boundary", () => {
    assert.equal(units.lengthText(25.4, "inch"), "1.0000");
    assert.equal(units.lengthText(-0.00001, "inch"), "0.0000");
    assert.equal(units.lengthText(12.3456, "mm"), "12.346");
    assert.equal(units.lengthText(NaN, "mm"), "—");
    assert.equal(units.lengthWithUnit(50.8, "inch"), "2.0000 in");
    assert.equal(units.pointText([25.4, -50.8, 0], "inch"), "X1.0000 Y-2.0000 Z0.0000");
    assert.equal(units.feedText(254, "inch"), "10.0 in/min");
    assert.equal(units.feedText(1200, "mm"), "1200 mm/min");
    assert.equal(units.feedText(0, "mm"), "rapid");
    assert.equal(units.durationText(12.34), "12.3 s");
    assert.equal(units.durationText(125), "2:05");
    assert.equal(units.durationText(3725), "1:02:05");
  });

  test("progress callback reports the stages (UI only)", () => {
    const stages = [];
    const fn = mod.addFunction((stage, fraction) => stages.push([stage, fraction]), "vid");
    mod._hsim_set_progress(fn);
    const loud = runRaw(contour);
    mod._hsim_set_progress(0);
    mod.removeFunction(fn);
    const quiet = runRaw(contour);
    assert.equal(loud.json, quiet.json);
    assert.equal(stages[0][0], 1);
    assert.equal(stages[stages.length - 1][0], 6);
    // V4 (stage 4) reports its own progress through to the end.
    const v4 = stages.filter(([s]) => s === 4).map(([, f]) => f);
    assert.ok(v4.length >= 3, `V4 progress calls: ${v4.length}`);
    assert.equal(v4[0], 0);
    assert.equal(v4[v4.length - 1], 1);
    for (let k = 1; k < v4.length; ++k) assert.ok(v4[k] >= v4[k - 1]);
  });

  // ---- Revision 3: setup editor (app/web/setup_editor.js) and hsim_validate_setup ----

  const shopJob = read("fixtures/hsim/jobs/shop_template.job.json");
  const shopEditors = () => ({
    job: se.createEditor(shopJob, "job"),
    machine: se.createEditor(shopMachine, "machine", { entryUnits: "inch" }),
  });
  // positioning_feed is confirmed in the shop file (the post fixes it at 300 in/min); the editor
  // tests for that field mark it as a placeholder again.
  const shopMachineFeedPlaceholder = (() => {
    const d = JSON.parse(shopMachine);
    d.placeholders.push({ field: "shop_rules.positioning_feed", note: "test: the post's high feed" });
    return JSON.stringify(d, null, 2);
  })();
  const feedEditor = () => se.createEditor(shopMachineFeedPlaceholder, "machine", { entryUnits: "inch" });
  const leafText = (ed, id) => se.findLeaf(ed, id).text;

  test("setup editor: lists every placeholder of the shop files, grouped by control screen", () => {
    const { job, machine } = shopEditors();
    const jobDoc = JSON.parse(shopJob);
    const machineDoc = JSON.parse(shopMachine);
    assert.equal(job.error, "");
    assert.equal(job.entryUnits, "inch");
    assert.deepEqual(job.entries.map((e) => e.field), jobDoc.placeholders.map((p) => p.field));
    assert.deepEqual(job.entries.map((e) => e.note), jobDoc.placeholders.map((p) => p.note));
    assert.deepEqual(machine.entries.map((e) => e.field), machineDoc.placeholders.map((p) => p.field));
    for (const e of [...job.entries, ...machine.entries]) {
      assert.ok(!e.missing, e.field);
      assert.ok(e.leaves.length > 0, e.field);
    }
    const groups = se.groupsOf(job).map((g) => g.id);
    assert.deepEqual(groups, ["work_offsets", "g52", "tool_offsets", "length_reference", "tools", "boring_bars", "stock_fixtures"]);
    assert.equal(se.findEntry(job, "length_offsets.2").group, "tool_offsets");
    assert.equal(se.findEntry(machine, "controller_settings.g28_cancels_length_offset").group, "behaviour");
    assert.equal(se.findEntry(machine, "links[1].joint.min").group, "travels");
    // Tool changer (umbrella): placeholder lengths in their own group, shown in inch.
    assert.equal(se.findEntry(machine, "tool_changer.diameter").group, "tool_changer");
    assert.equal(leafText(machine, "tool_changer.diameter"), "26.8898");   // 683 mm
    assert.equal(se.findLeaf(machine, "tool_changer.diameter").unit, "in");
    assert.equal(se.findLeaf(machine, "tool_changer.center_in[0]").label, "center_in X");
    assert.equal(leafText(machine, "tool_changer.center_in[0]"), "-10.9843");   // -279 mm
    // Inch entry with the control's four decimals; the machine file's mm shown in inch.
    assert.equal(leafText(job, "work_offsets.G54[0]"), "-15.0000");
    assert.equal(se.findLeaf(job, "work_offsets.G54[0]").unit, "in");
    assert.equal(se.findLeaf(job, "work_offsets.G54[0]").label, "G54 X");
    assert.equal(leafText(job, "tool_length_reference.gauge_length"), "6.0000");
    assert.equal(leafText(job, "tool_library.tools[0].gauge_length"), "4.0000");
    assert.equal(leafText(job, "tool_library.tools[0].stick_out"), "1.5000");
    assert.equal(leafText(job, "tool_library.tools[0].cutter.flute_length"), "1.2500");
    assert.equal(leafText(job, "boring_bars[0].insert_reach"), "0.3750");
    assert.equal(leafText(job, "boring_bars[0].insert_direction_deg"), "unset");
    assert.equal(leafText(job, "g52_at_start[0]"), "");   // "unset" on the control page until read
    assert.equal(leafText(machine, "links[2].joint.min"), "-40.0000");   // -1016 mm (VF-3 catalogue placeholder)
    assert.equal(se.findLeaf(machine, "links[2].joint.rapid_rate").unit, "in/min");
    assert.equal(leafText(machine, "links[2].joint.rapid_rate"), "710.0");
    // tool_change_xy was answered (stay); g28_cancels_length_offset is still a placeholder.
    assert.deepEqual(se.findLeaf(machine, "controller_settings.g28_cancels_length_offset").options, ["unset", "true", "false"]);
    assert.deepEqual(se.findLeaf(machine, "controller_settings.g53_ignores_length_offset").options, ["unset", "true", "false"]);
    assert.equal(se.findLeaf(machine, "controller_settings.max_subprogram_nesting").kind, "integer");  // tool_capacity answered (20)
    // shop_rules.positioning_feed: confirmed in the shop file, so not listed; as a placeholder it
    // is a feed (in/min on an inch entry) or "unset".
    assert.equal(se.findEntry(machine, "shop_rules.positioning_feed"), null);
    const fe = feedEditor();
    assert.equal(se.findEntry(fe, "shop_rules.positioning_feed").group, "identity");
    assert.equal(se.findLeaf(fe, "shop_rules.positioning_feed").kind, "numberOrUnset");
    assert.equal(se.findLeaf(fe, "shop_rules.positioning_feed").unit, "in/min");
    assert.equal(leafText(fe, "shop_rules.positioning_feed"), "300.0");   // 7620 mm/min
    // Nothing edited: the written files read back unchanged (placeholders and values).
    const jb = se.buildFile(job);
    assert.deepEqual(jb.errors, []);
    assert.deepEqual(JSON.parse(jb.text), jobDoc);
    assert.deepEqual(JSON.parse(se.buildFile(machine).text), machineDoc);
  });

  test("setup editor: positioning_feed is typed in in/min, written in mm/min, or unset", () => {
    const edit = (text) => {
      const machine = feedEditor();
      se.setLeafText(machine, "shop_rules.positioning_feed", text);
      se.setConfirmed(machine, "shop_rules.positioning_feed", true);
      return se.buildFile(machine);
    };
    const fast = edit("400");
    assert.deepEqual(fast.errors, []);
    const doc = JSON.parse(fast.text);
    assert.equal(doc.shop_rules.positioning_feed, 10160);
    assert.ok(!doc.placeholders.some((p) => p.field === "shop_rules.positioning_feed"));
    assert.equal(JSON.parse(edit("unset").text).shop_rules.positioning_feed, "unset");
    assert.ok(edit("fast").errors.length > 0);
  });

  test("setup editor: confirmed fields leave placeholders and load back through the engine", () => {
    const { job, machine } = shopEditors();
    se.setLeafText(job, "work_offsets.G54[0]", "-14.1234");
    se.setLeafText(job, "work_offsets.G54[1]", "-8.5");
    se.setLeafText(job, "work_offsets.G54[2]", "-11.9876");
    se.setConfirmed(job, "work_offsets.G54", true);
    for (const [k, v] of [[0, "0"], [1, "0."], [2, "-.0000"]]) se.setLeafText(job, `g52_at_start[${k}]`, v);
    se.setConfirmed(job, "g52_at_start", true);
    se.setLeafText(job, "length_offsets.2.geometry", "-2.0312");
    se.setLeafText(job, "length_offsets.2.wear", "-0.0011");
    se.setConfirmed(job, "length_offsets.2", true);
    se.setLeafText(job, "tool_length_reference.gauge_length", "6.1250");
    se.setConfirmed(job, "tool_length_reference.gauge_length", true);
    se.setLeafText(machine, "links[1].joint.min", "-16.0000");
    se.setConfirmed(machine, "links[1].joint.min", true);
    se.setLeafText(machine, "controller_settings.g28_cancels_length_offset", "true");
    se.setConfirmed(machine, "controller_settings.g28_cancels_length_offset", true);
    se.setLeafText(machine, "links[1].joint.rapid_rate", "710");
    se.setConfirmed(machine, "links[1].joint.rapid_rate", true);
    const jb = se.buildFile(job);
    const mb = se.buildFile(machine);
    assert.deepEqual(jb.errors, []);
    assert.deepEqual(mb.errors, []);
    assert.deepEqual(jb.removed, ["g52_at_start", "tool_length_reference.gauge_length", "work_offsets.G54", "length_offsets.2"]);
    // The job keeps its units and key order.
    const jd = JSON.parse(jb.text);
    assert.equal(jd.units, "inch");
    assert.deepEqual(Object.keys(jd), Object.keys(JSON.parse(shopJob)));
    assert.deepEqual(jd.work_offsets.G54, [-14.1234, -8.5, -11.9876]);
    assert.deepEqual(jd.g52_at_start, [0, 0, 0]);
    // The machine file is mm: inch entries converted.
    const md = JSON.parse(mb.text);
    assert.equal(md.links[1].joint.min, -406.4);
    assert.equal(md.links[1].joint.rapid_rate, 18034);
    assert.equal(md.controller_settings.g28_cancels_length_offset, true);
    assert.equal(md.links[2].joint.min, -1016);   // untouched value kept exactly
    const v = callHsimValidate(mod, mb.text, jb.text);
    assert.equal(v.apiRevision, 4);
    assert.deepEqual(v.machine, { ok: true });
    assert.deepEqual(v.job, { ok: true });
    const s = v.setup;
    for (const f of jb.removed) assert.ok(!s.jobPlaceholders.some((p) => p.field === f), f);
    for (const f of mb.removed) assert.ok(!s.machinePlaceholders.some((p) => p.field === f), f);
    assert.equal(s.jobPlaceholders.length, JSON.parse(shopJob).placeholders.length - 4);
    // inch -> mm through the engine's reader (setup panel data).
    const g54 = s.workOffsets.find((w) => w.code === "G54").value;
    assert.ok(Math.abs(g54[0] - -14.1234 * 25.4) < 1e-9, String(g54[0]));
    assert.ok(Math.abs(g54[2] - -11.9876 * 25.4) < 1e-9);
    assert.ok(Math.abs(s.lengthRegisters["2"].geometry - -2.0312 * 25.4) < 1e-9);
    assert.ok(Math.abs(s.lengthRegisters["2"].wear - -0.0011 * 25.4) < 1e-9);
    assert.ok(Math.abs(s.lengthReference.referenceGaugeLength - 6.125 * 25.4) < 1e-9);
    // Validation does not disturb the last run's result.
    const before = run(contour);
    callHsimValidate(mod, mb.text, jb.text);
    assert.equal(before.header.status, "verified");
  });

  test("setup editor: an unconfirmed edit keeps its placeholder", () => {
    const { job } = shopEditors();
    se.setLeafText(job, "work_offsets.G54[0]", "-14.1234");
    se.setLeafText(job, "length_offsets.3.geometry", "-1.4987");
    se.setConfirmed(job, "length_offsets.3", true);
    se.setConfirmed(job, "length_offsets.3", false);   // un-ticked again
    const jb = se.buildFile(job);
    assert.deepEqual(jb.errors, []);
    assert.deepEqual(jb.removed, []);
    const jd = JSON.parse(jb.text);
    assert.equal(jd.work_offsets.G54[0], -14.1234);   // value saved (progress) ...
    assert.ok(jd.placeholders.some((p) => p.field === "work_offsets.G54"));   // ... still a placeholder
    assert.ok(jd.placeholders.some((p) => p.field === "length_offsets.3"));
    const v = callHsimValidate(mod, shopMachine, jb.text);
    assert.equal(v.job.ok, true);
    assert.ok(v.setup.jobPlaceholders.some((p) => p.field === "work_offsets.G54"));
    assert.equal(v.setup.jobPlaceholders.length, JSON.parse(shopJob).placeholders.length);
    // Still "cannot verify" when run.
    const r = run(contour, { machine: shopMachine, job: jb.text });
    assert.equal(r.header.status, "cannot verify");
    assert.ok(prerun(r, "placeholder_data").length > 0);
  });

  test("setup editor: invalid values show the editor's or the reader's error with the field path", () => {
    const { job, machine } = shopEditors();
    // Not a number: the editor refuses to write the file.
    se.setLeafText(job, "work_offsets.G54[1]", "-8.0.1");
    let jb = se.buildFile(job);
    assert.equal(jb.text, null);
    assert.equal(jb.errors.length, 1);
    assert.equal(jb.errors[0].leafId, "work_offsets.G54[1]");
    se.setLeafText(job, "work_offsets.G54[1]", "-8.0000");
    // Two of three G52 values.
    se.setLeafText(job, "g52_at_start[0]", "0");
    assert.equal(se.buildFile(job).errors[0].leafId, "g52_at_start[1]");
    se.setLeafText(job, "g52_at_start[0]", "");
    // A number the reader refuses: the engine names the field.
    se.setLeafText(job, "length_check_tolerance", "0");
    se.setConfirmed(job, "length_check_tolerance", true);
    jb = se.buildFile(job);
    assert.deepEqual(jb.errors, []);
    let v = callHsimValidate(mod, shopMachine, jb.text);
    assert.equal(v.job.ok, false);
    assert.equal(v.setup, null);
    let e = se.readerError(v.job.error);
    assert.equal(e.file, "job");
    assert.equal(e.path, "length_check_tolerance");
    assert.equal(se.locatePath(job, e.path).leaf.id, "length_check_tolerance");
    // A tool length deeper in the file.
    const { job: job2 } = shopEditors();
    se.setLeafText(job2, "tool_library.tools[0].stick_out", "9.0000");   // longer than the tool
    v = callHsimValidate(mod, shopMachine, se.buildFile(job2).text);
    assert.equal(v.job.ok, false);
    e = se.readerError(v.job.error);
    assert.ok(e.path.startsWith("tool_library.tools[0]"), v.job.error);
    assert.equal(se.locatePath(job2, e.path).entry.field, "tool_library.tools[0]");
    // Machine file: a travel with min > max.
    se.setLeafText(machine, "links[3].joint.min", "1.0000");
    v = callHsimValidate(mod, se.buildFile(machine).text, shopJob);
    assert.equal(v.machine.ok, false);
    assert.equal(v.job.ok, true);
    e = se.readerError(v.machine.error);
    assert.equal(e.file, "machine");
    assert.ok(e.path.startsWith("links[3].joint"), v.machine.error);
    assert.ok(se.locatePath(machine, e.path).entry.field.startsWith("links[3].joint"));
  });

  test("setup editor: the checklist lists every placeholder with its note", () => {
    const { job, machine } = shopEditors();
    const rows = se.checklist([machine, job]);
    const listed = rows.flatMap((g) => g.entries.map((e) => `${g.file}:${e.field}:${e.note}`));
    const want = [
      ...JSON.parse(shopMachine).placeholders.map((p) => `machine:${p.field}:${p.note}`),
      ...JSON.parse(shopJob).placeholders.map((p) => `job:${p.field}:${p.note}`),
    ];
    assert.deepEqual([...listed].sort(), [...want].sort());
    for (const g of rows) for (const e of g.entries) assert.ok(e.lines.length > 0, e.field);
    const g54 = rows.find((g) => g.file === "job" && g.entries.some((e) => e.field === "work_offsets.G54"));
    assert.deepEqual(g54.entries[0].lines.map((l) => l.label), ["G54 X", "G54 Y", "G54 Z"]);
    const text = se.checklistText([machine, job]);
    for (const p of [...JSON.parse(shopMachine).placeholders, ...JSON.parse(shopJob).placeholders]) {
      assert.ok(text.includes(p.note), p.field);
    }
  });

  // ---- Revision 4: block delete "either" (the operator may run the switch on or off) ----

  const eitherMachine = edit(testMachine, '"block_delete": true', '"block_delete": "either"');
  // Dangerous only with the switch OFF: a block-deleted rapid into the stock (line 6).
  const slashPlunge = "%\nO11\nT1 M06\nG00 G90 G54 X50. Y30. S5000 M03\nG43 H01 Z5.\n/ G00 Z-3.\nG00 Z25.\nM30\n%\n";

  test("block delete either: both positions are checked; the issue says OFF; the playback shows one run", () => {
    assert.equal(run(slashPlunge).header.status, "verified");   // fixed switch ON: the line is skipped
    const r = run(slashPlunge, { machine: eitherMachine });
    const h = r.header;
    assert.equal(h.status, "issues found");
    assert.equal(h.blockDelete.setting, "either");
    assert.equal(h.blockDelete.shown, "off");
    assert.deepEqual(h.blockDelete.runs.map((x) => [x.position, x.status]), [["on", "verified"], ["off", "issues found"]]);
    const hit = h.issues.find((i) => i.kind === "rapid_into_stock");
    assert.ok(hit);
    assert.equal(hit.line, 6);
    assert.equal(hit.blockDelete, "off");
    assert.ok(Number.isFinite(hit.time));   // placed: the OFF run is the one shown
    assert.equal(h.motionCount, h.blockDelete.runs[1].motionCount);
    assert.equal(arrayOf(r, "motion/t0", Float64Array).length, h.motionCount);
    // Showing the ON run: same verdict and issue, now without a place; the choice does not carry
    // over to the next run.
    const on = run(slashPlunge, { machine: eitherMachine, blockDeleteShown: "on" }).header;
    assert.equal(on.status, "issues found");
    assert.equal(on.blockDelete.shown, "on");
    const unplaced = on.issues.find((i) => i.kind === "rapid_into_stock");
    assert.equal(unplaced.blockDelete, "off");
    assert.equal(unplaced.time, null);
    assert.equal(unplaced.position, null);
    assert.equal(on.motionCount, on.blockDelete.runs[0].motionCount);
    assert.equal(run(slashPlunge, { machine: eitherMachine }).header.blockDelete.shown, "off");
    // Deterministic.
    const a = runRaw(slashPlunge, { machine: eitherMachine });
    const b = runRaw(slashPlunge, { machine: eitherMachine });
    assert.equal(a.json, b.json);
    assert.deepEqual(new Uint8Array(a.data), new Uint8Array(b.data));
  });

  test("block delete either: a program without '/' lines runs once", () => {
    const h = run(contour, { machine: eitherMachine }).header;
    assert.equal(h.status, "verified");
    assert.deepEqual(h.blockDelete.runs.map((x) => x.position), ["both"]);
    assert.ok(h.assumptions[0].includes("checked once"));
  });

  test("setup editor: block_delete offers true, false and either", () => {
    const d = JSON.parse(testMachine);
    d.placeholders.push({ field: "controller_settings.block_delete", note: "test: block delete switch" });
    const ed = se.createEditor(JSON.stringify(d, null, 2), "machine");
    assert.deepEqual(se.findLeaf(ed, "controller_settings.block_delete").options, ["true", "false", "either"]);
    se.setLeafText(ed, "controller_settings.block_delete", "either");
    se.setConfirmed(ed, "controller_settings.block_delete", true);
    const built = se.buildFile(ed);
    assert.deepEqual(built.errors, []);
    const doc = JSON.parse(built.text);
    assert.equal(doc.controller_settings.block_delete, "either");
    assert.ok(!doc.placeholders.some((p) => p.field === "controller_settings.block_delete"));
    const v = callHsimValidate(mod, built.text, viseJob);
    assert.deepEqual(v.machine, { ok: true });
  });

  // ---- RFC 0011 card C5a: version 3 files in the editor, converted only on request ----

  test("setup editor: a version 3 machine file is edited as version 3 and converted only by the engine", () => {
    const v3Shop = read("fixtures/hsim/v3/shop_haas_vmc.machine.json");
    const ed = se.createEditor(v3Shop, "machine", { entryUnits: "inch" });
    assert.equal(se.fileVersion(ed), 3);
    assert.equal(se.fileVersion(se.createEditor(shopMachine, "machine")), 4);
    // The /3 setting fields keep their /3 names and groups.
    assert.equal(se.findEntry(ed, "controller_profile.g28_cancels_length_offset").group, "behaviour");
    assert.equal(se.findEntry(ed, "controller_profile.arc_radius_tolerance").group, "control");
    assert.equal(ed.entryUnits, "inch");
    se.setLeafText(ed, "controller_profile.g28_cancels_length_offset", "true");
    se.setConfirmed(ed, "controller_profile.g28_cancels_length_offset", true);
    const built = se.buildFile(ed);
    assert.deepEqual(built.errors, []);
    assert.equal(JSON.parse(built.text).schema, "hsim.machine/3");   // buildFile does not convert
    // The download's conversion: the engine's, proved, with the setting carried over.
    const c = callHsimConvert(mod, built.text);
    assert.equal(c.ok, true);
    assert.equal(c.kind, "machine");
    assert.equal(c.converted, true);
    const d = JSON.parse(c.text);
    assert.equal(d.schema, "hsim.machine/4");
    assert.deepEqual(d.controller_profile, { path: "haas_classic.controller.json", id: "haas-classic-mill-9x" });
    assert.equal(d.controller_settings.g28_cancels_length_offset, true);
    assert.equal(d.controller_settings.coordinate_system, "persistent_through_reset");
    assert.ok(!d.placeholders.some((p) => p.field === "controller_profile.g28_cancels_length_offset"));
    assert.ok(d.placeholders.some((p) => p.field === "controller_settings.arc_radius_tolerance"));
    assert.deepEqual(callHsimValidate(mod, c.text, shopJob).machine, { ok: true });
    // A /4 file comes back unchanged; a /3 job only changes its schema; the K1's /3 file is refused.
    const same = callHsimConvert(mod, shopMachine);
    assert.equal(same.converted, false);
    assert.equal(same.text, shopMachine);
    const v3Job = read("fixtures/hsim/v3/shop_template.job.json");
    const j = callHsimConvert(mod, v3Job);
    assert.equal(j.ok && j.kind === "job" && j.converted, true);
    assert.equal(j.text, v3Job.replace('"schema": "hsim.job/3"', '"schema": "hsim.job/4"'));
    const k1 = callHsimConvert(mod, read("fixtures/hsim/v3/infimaker_k1.machine.json"));
    assert.equal(k1.ok, false);
    assert.ok(k1.error.startsWith("machine: hsim.machine/3 means the Haas classic dialect"));
  });

  test("setup editor: the K1 placeholder (version 4) lists its rotary placeholders", () => {
    const ed = se.createEditor(read("fixtures/hsim/machines/infimaker_k1.machine.json"), "machine");
    assert.equal(se.findEntry(ed, "rotary.B").group, "rotary");
    assert.equal(se.findEntry(ed, "rapid_path").group, "rotary");
    assert.deepEqual(se.findLeaf(ed, "rotary.C.wrap").options, ["unset", "not_continuous", "unwound", "shortest_path", "signed_direction"]);
    assert.deepEqual(se.findLeaf(ed, "rapid_path").options, ["unset", "synchronized", "independent_axes"]);
    assert.equal(se.findEntry(ed, "controller_profile").group, "control");
  });

  // ---- Offset pages (app/web/offset_page.js): TOOL OFFSET and WORK ZERO OFFSET entry ----

  const shopVacuumJob = read("fixtures/hsim/jobs/shop_vacuum_template.job.json");
  const shopPage = () => op.createOffsetPage(shopJob, shopMachine);
  const fillRow = (page, n, hg, hw, dg, dw) => {
    if (hg !== undefined) op.setCell(page, `length_offsets.${n}.geometry`, hg);
    if (hw !== undefined) op.setCell(page, `length_offsets.${n}.wear`, hw);
    if (dg !== undefined) op.setCell(page, `diameter_offsets.${n}.geometry`, dg);
    if (dw !== undefined) op.setCell(page, `diameter_offsets.${n}.wear`, dw);
  };
  const rowMessages = (page, n) => op.offsetChecks(page).rows[n].messages;

  test("offset pages: one row per pocket, placeholders start blank, unchanged files round-trip byte for byte", () => {
    const page = shopPage();
    assert.equal(page.error, "");
    assert.equal(page.units, "inch");
    assert.equal(page.digits, 4);
    assert.equal(page.capacity, 20);
    assert.deepEqual(page.rows.map((r) => r.num), Array.from({ length: 20 }, (_, i) => i + 1));
    // H1..H4, D2, D3, G54 and G52 are placeholders: blank, the file's guess as a hint.
    const h2 = page.rows[1].groups.length_offsets;
    assert.ok(h2.placeholder);
    assert.deepEqual(h2.cells.map((c) => [c.text, c.hint]), [["", "-2.0000"], ["", "0.0000"]]);
    assert.equal(op.cellText(page, "work_offsets.G54[0]"), "");
    assert.equal(page.work[0].group.cells[0].hint, "-15.0000");
    assert.equal(op.cellText(page, "g52_at_start[0]"), "");
    assert.equal(op.cellText(page, "length_offsets.5.geometry"), "");
    for (const [job, machine] of [[shopJob, shopMachine], [shopVacuumJob, shopMachine], [viseJob, testMachine]]) {
      const b = op.buildJob(op.createOffsetPage(job, machine));
      assert.deepEqual(b.errors, []);
      assert.deepEqual(b.removed, []);
      assert.equal(b.text, job);
    }
    // A non-placeholder file shows its values as the control would (mm: 3 decimals).
    const vise = op.createOffsetPage(viseJob, testMachine);
    assert.equal(op.cellText(vise, "length_offsets.11.geometry"), "75.000");
    assert.equal(op.cellText(vise, "work_offsets.G54[2]"), "-400.000");
    assert.equal(op.cellText(vise, "g52_at_start[1]"), "0.000");
    // A written file loads back and writes unchanged.
    fillRow(page, 2, "-2.0312", "-.0011", "0.5", "0");
    const once = op.buildJob(page).text;
    assert.equal(op.buildJob(op.createOffsetPage(once, shopMachine)).text, once);
  });

  test("offset pages: a blank cell is not zero; 0 is allowed; blank rows are left out", () => {
    const page = shopPage();
    fillRow(page, 5, "0", "0");            // an empty pocket typed as the control shows it
    fillRow(page, 7, "1.2500", "", "", "");   // wear left blank
    let b = op.buildJob(page);
    assert.equal(b.text, null);
    assert.deepEqual(b.errors.map((e) => e.cell), ["length_offsets.7.wear"]);
    assert.match(b.errors[0].message, /blank cell is not zero/);
    fillRow(page, 7, "", "");
    b = op.buildJob(page);
    assert.deepEqual(b.errors, []);
    const d = JSON.parse(b.text);
    assert.deepEqual(d.length_offsets["5"], { geometry: 0, wear: 0 });
    assert.ok(!("7" in d.length_offsets));
    assert.ok(!("6" in d.length_offsets));
    assert.ok(!("5" in d.diameter_offsets));
    // Placeholder rows left blank keep the file's value (and placeholder).
    assert.deepEqual(d.length_offsets["3"], { geometry: -1.5, wear: 0 });
    assert.equal(d.g52_at_start, "unset");
    // A row that is not a placeholder and is cleared leaves the file.
    const vise = op.createOffsetPage(viseJob, testMachine);
    fillRow(vise, 11, "", "", "", "");
    const vd = JSON.parse(op.buildJob(vise).text);
    assert.ok(!("11" in vd.length_offsets) && !("11" in vd.diameter_offsets));
    // Partial work offsets and G52 are errors too.
    op.setCell(page, "work_offsets.G55[0]", "1.0");
    op.setCell(page, "g52_at_start[2]", "0");
    b = op.buildJob(page);
    assert.deepEqual(b.errors.map((e) => e.cell), ["work_offsets.G55[1]", "g52_at_start[0]"]);
  });

  test("offset pages: cells that do not parse are errors on the cell; control forms parse", () => {
    const page = shopPage();
    fillRow(page, 2, "abc", "-.5", "1.23456", "1e3");
    fillRow(page, 3, "-15.", "+0.0010");
    const b = op.buildJob(page);
    assert.equal(b.text, null);
    assert.deepEqual(b.errors.map((e) => e.cell), ["length_offsets.2.geometry", "diameter_offsets.2.geometry", "diameter_offsets.2.wear"]);
    assert.match(op.cellProblem(page, "diameter_offsets.2.geometry"), /more than 4 decimals/);
    assert.equal(op.cellProblem(page, "length_offsets.2.wear"), "");
    assert.equal(op.cellProblem(page, "length_offsets.9.wear"), "");   // blank: not an error by itself
    fillRow(page, 2, "-2.0312", "-.5", "0.5", "0");
    const d = JSON.parse(op.buildJob(page).text);
    assert.deepEqual(d.length_offsets["2"], { geometry: -2.0312, wear: -0.5 });
    assert.deepEqual(d.length_offsets["3"], { geometry: -15, wear: 0.001 });
    // mm jobs: 3 decimals.
    const vise = op.createOffsetPage(viseJob, testMachine);
    op.setCell(vise, "length_offsets.1.wear", "0.0101");
    assert.match(op.cellProblem(vise, "length_offsets.1.wear"), /more than 3 decimals/);
  });

  test("offset pages: a filled row removes only its placeholders; inch stays inch; the engine reads it", () => {
    const page = shopPage();
    fillRow(page, 1, "0", "0");
    fillRow(page, 2, "-2.0312", "-0.0011", "0.5000", "0");
    fillRow(page, 7, "1.5", "0");   // a tool from another job in the carousel: no placeholder
    ["-14.1234", "-8.5", "-11.9876"].forEach((v, k) => op.setCell(page, `work_offsets.G54[${k}]`, v));
    ["0", "0.", "-.0000"].forEach((v, k) => op.setCell(page, `g52_at_start[${k}]`, v));
    const b = op.buildJob(page);
    assert.deepEqual(b.errors, []);
    assert.deepEqual(b.removed, ["g52_at_start", "work_offsets.G54", "length_offsets.1", "length_offsets.2", "diameter_offsets.2"]);
    const d = JSON.parse(b.text);
    const before = JSON.parse(shopJob);
    assert.deepEqual(d.placeholders.map((p) => p.field), before.placeholders.map((p) => p.field).filter((f) => !b.removed.includes(f)));
    assert.equal(d.units, "inch");
    assert.deepEqual(Object.keys(d), Object.keys(before));
    assert.deepEqual(Object.keys(d.length_offsets), ["1", "2", "3", "4", "7"]);
    assert.deepEqual(d.length_offsets["2"], { geometry: -2.0312, wear: -0.0011 });
    assert.deepEqual(d.work_offsets, { G54: [-14.1234, -8.5, -11.9876] });
    assert.deepEqual(d.g52_at_start, [0, 0, 0]);
    assert.deepEqual(d.diameter_offsets["3"], before.diameter_offsets["3"]);   // D3 left blank: kept
    const v = callHsimValidate(mod, shopMachine, b.text);
    assert.deepEqual(v.job, { ok: true });
    assert.ok(Math.abs(v.setup.lengthRegisters["2"].geometry - -2.0312 * 25.4) < 1e-9);
    assert.ok(Math.abs(v.setup.lengthRegisters["7"].geometry - 1.5 * 25.4) < 1e-9);
    for (const f of b.removed) assert.ok(!v.setup.jobPlaceholders.some((p) => p.field === f), f);
    assert.ok(v.setup.jobPlaceholders.some((p) => p.field === "length_offsets.3"));
    // A finer placeholder inside a row leaves with the row; a coarser one stays.
    const doc = JSON.parse(shopJob);
    doc.placeholders.push({ field: "length_offsets.9.wear", note: "test" });
    doc.length_offsets["9"] = { geometry: 1, wear: 0 };
    doc.placeholders.push({ field: "work_offsets", note: "test: whole page" });
    const p2 = op.createOffsetPage(JSON.stringify(doc), shopMachine);
    assert.equal(op.cellText(p2, "length_offsets.9.geometry"), "");
    fillRow(p2, 9, "1.0", "0");
    ["1", "2", "3"].forEach((x, k) => op.setCell(p2, `work_offsets.G54[${k}]`, x));
    const b2 = op.buildJob(p2);
    assert.deepEqual(b2.removed, ["work_offsets.G54", "length_offsets.9.wear"]);
    assert.ok(JSON.parse(b2.text).placeholders.some((p) => p.field === "work_offsets"));
  });

  test("offset pages: all 20 rows by paste, numeric register order, deterministic output", () => {
    const lines = [];
    for (let n = 1; n <= 20; ++n) lines.push([n, n === 1 ? "0" : (-3 + n / 10).toFixed(4), "0", (n / 16).toFixed(4), "-.0010"].join("\t"));
    lines.push("G54  -14.1234 -8.5 -11.9876", "G52,0,0,0");
    const typed = shopPage();
    const r = op.pasteRows(typed, lines.reverse().join("\r\n"));
    assert.deepEqual(r.errors, []);
    assert.equal(r.rows.length, 22);
    const b = op.buildJob(typed);
    assert.deepEqual(b.errors, []);
    const d = JSON.parse(b.text);
    const order = Array.from({ length: 20 }, (_, i) => String(i + 1));
    assert.deepEqual(Object.keys(d.length_offsets), order);
    assert.deepEqual(Object.keys(d.diameter_offsets), order);
    assert.ok(b.text.indexOf('"2": {') < b.text.indexOf('"10": {'));
    assert.equal(d.length_offsets["12"].geometry, -1.8);
    assert.ok(!d.placeholders.some((p) => /^(length|diameter)_offsets\.|^work_offsets\.G54$|^g52_at_start$/.test(p.field)));
    // Same values typed cell by cell in another order: the same bytes.
    const other = shopPage();
    const ids = op.cellOrder(other).slice().reverse();
    for (const id of ids) {
      const t = op.cellText(typed, id);
      if (t !== "") op.setCell(other, id, t);
    }
    assert.equal(op.buildJob(other).text, b.text);
    assert.equal(op.buildJob(shopPage()).text, op.buildJob(shopPage()).text);
    const v = callHsimValidate(mod, shopMachine, b.text);
    assert.deepEqual(v.job, { ok: true });
    assert.equal(Object.keys(v.setup.lengthRegisters).length, 20);
    // Paste errors name the line; a block pasted into a cell fills right and down from it.
    const p = shopPage();
    const bad = op.pasteRows(p, "21 1 0\nT5 1 0\nG55 1 2");
    assert.deepEqual(bad.errors.map((e) => e.line), [1, 2, 3]);
    const g = op.pasteAt(p, "length_offsets.5.wear", "0.0010\t0.25\n0\t0.375");
    assert.ok(g.handled);
    assert.equal(op.cellText(p, "length_offsets.5.wear"), "0.0010");
    assert.equal(op.cellText(p, "diameter_offsets.5.geometry"), "0.25");
    assert.equal(op.cellText(p, "diameter_offsets.6.geometry"), "0.375");
    assert.equal(op.pasteAt(p, "length_offsets.5.wear", "0.5").handled, false);
  });

  test("offset pages: row checks (reference tool H, job tool without H, L vs gauge length, carousel tools)", () => {
    const page = shopPage();
    fillRow(page, 1, "0.0100", "0");
    assert.ok(rowMessages(page, 1).some((m) => m.level === "warn" && /reference tool T1: H should read 0/.test(m.text)));
    fillRow(page, 1, "0", "-0.0000");
    assert.ok(rowMessages(page, 1).some((m) => m.level === "ok"));
    fillRow(page, 1, "", "");   // a placeholder left blank: the guess is used, never "ok"
    assert.ok(rowMessages(page, 1).some((m) => m.level === "warn" && /placeholder/.test(m.text)));
    assert.ok(!rowMessages(page, 1).some((m) => m.level === "ok"));
    // L = H + Haimer length; T2's gauge length is 4.0 in, the Haimer 6.0 in, tolerance 0.002 in.
    fillRow(page, 2, "-2.0312", "0");
    const c2 = op.offsetChecks(page).rows[2];
    assert.ok(Math.abs(c2.length - 3.9688) < 1e-12);
    assert.ok(c2.messages.some((m) => m.level === "warn" && /T2: L 3\.9688 in vs gauge length 4\.0000 in, -0\.0312/.test(m.text)));
    fillRow(page, 2, "-2.0010", "0.0000");
    assert.ok(rowMessages(page, 2).some((m) => m.level === "ok" && /T2/.test(m.text)));
    // The same difference as the engine's setup panel (mm there).
    fillRow(page, 2, "-2.0312", "0");
    const v = callHsimValidate(mod, shopMachine, op.buildJob(page).text);
    const t2 = v.setup.toolTable.find((t) => t.number === 2);
    assert.ok(Math.abs(t2.lengthDifference / 25.4 - (op.offsetChecks(page).rows[2].length - 4.0)) < 1e-9);
    assert.equal(t2.lengthMismatch, true);
    // A job tool whose H register is blank.
    const doc = JSON.parse(shopJob);
    delete doc.length_offsets["3"];
    doc.placeholders = doc.placeholders.filter((p) => p.field !== "length_offsets.3");
    const p2 = op.createOffsetPage(JSON.stringify(doc), shopMachine);
    assert.ok(rowMessages(p2, 3).some((m) => m.level === "warn" && /T3 uses H3, which is blank/.test(m.text)));
    // A non-zero H no job tool uses: a tool left in the carousel.
    fillRow(page, 12, "1.5", "0");
    assert.ok(rowMessages(page, 12).some((m) => /carousel/.test(m.text) && /L 7\.5000 in/.test(m.text)));
    fillRow(page, 13, "0", "0");
    assert.deepEqual(rowMessages(page, 13), []);
    assert.ok(op.offsetChecks(page).notes.some((n) => /reference tool length/.test(n)));
  });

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
