// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
//
// hsim web app: wires the file inputs (machine file, job file, program, subprograms), the engine
// worker, the program view, playback, the issue list, and the machine view. Everything runs
// locally; files are read with the File API and never uploaded.
//
// Fail closed in the UI too: the banner says "Verified" only when the engine returned exactly
// "verified" in a result the app could fully decode. A worker failure, an unreadable result, a
// blob that does not match its table, an unknown status, or a cancelled check shows "cannot
// verify". Interpreter notes (severity "info") are listed and never change the banner.
//
// Units: the engine works in mm; every readout is converted here (units.js), in inch or mm as the
// Units menu says (default: inch when the job file or the control is in inch).
//
// Cycle time: the V8 estimate from the engine; the rapid and feed override menus re-estimate it
// in the worker (hsim_retime) without simulating again, and the playback clock follows.
//
// Setup editor (setup_editor_view.js): placeholders of the loaded files as a form; edited files are
// checked by the engine's readers in a worker of their own (so a long check does not hold them up,
// and Cancel does not lose them) and downloaded or used for the next run. Offset pages
// (offset_page_view.js): the control's TOOL OFFSET and WORK ZERO OFFSET pages as tables that write
// the job file's offsets.
import {
  createMachinePaths,
  createTimeline,
  jointMap,
  linkOffsets,
  machinePathsUntil,
  sampleTimeline,
  TimelineKind,
} from "./machine_model.js";
import { buildPath, stateAt } from "./path_model.js";
import { createPlayback } from "./playback.js";
import { createProgramView } from "./program_view.js";
import { largeProgram } from "./load_test.js";
import { loadRenderer } from "./renderer.js";
import { applyRetime, arrayOf, decodeResult, failureResult, headerProblem, meshOf, severityOf } from "./result_model.js";
import { createOffsetPageView } from "./offset_page_view.js";
import { createSetupEditorView } from "./setup_editor_view.js";
import { defaultSystem, durationText, feedText, jobUnitsOf, lengthText, pointText, unitSystem } from "./units.js";

const $ = (id) => document.getElementById(id);
const kSeverityLabel = { error: "Error", cannot_verify: "Cannot verify", warning: "Warning", info: "Note" };
const kStageName = {
  0: "loading the engine",
  1: "reading the setup files and pre-run checks",
  2: "interpreting the program",
  3: "estimating the cycle time",
  4: "simulating every motion on the machine model (V4)",
  5: "building the stock display",
  6: "writing the result",
};
// Share of the progress bar per stage (1..6): V4 dominates a run (about 80 % of the engine time on
// a 100k-motion program), the stock display most of the rest.
const kStageWeight = { 1: 0.01, 2: 0.02, 3: 0.01, 4: 0.8, 5: 0.15, 6: 0.01 };
const kMotionName = ["rapid", "feed", "arc", "G28 home"];
const kSegmentName = { 4: "M06: Z to tool change", 5: "M06: tool change" };
const kOffsetKindLabel = {
  work_offset: "G10",
  tool_length: "G10 length",
  tool_length_wear: "G10 length wear",
  diameter: "G10 diameter",
  diameter_wear: "G10 diameter wear",
  local_shift: "G52 shift",
  g92_shift: "G92 shift",
};
const kStageLabel = { input: "files", prerun: "pre-run", simulation: "simulation" };
const kKindLabel = {
  fixture_contact: "fixture contact",
  machine_contact: "machine contact",
  tool_changer_contact: "tool changer contact (M06)",
  holder_contact: "holder contact",
  shank_contact: "shank contact",
  spindle_contact: "spindle contact",
  rapid_into_stock: "rapid into stock",
  interpreter_note: "accepted, not modelled",
  near_miss: "near miss",
  axis_overtravel: "axis over travel",
  feed_over_limit: "feed over limit",
  spindle_off_feed: "feed with spindle off",
  spindle_speed_above_max: "spindle speed above machine max",
  cannot_verify: "cannot verify",
};

const state = {
  machine: null, // {name, text}
  job: null,
  program: null,
  subprograms: [], // [{name, text}]
  result: null, // decoded {header, arrays}
  path: null,
  timeline: null,
  machinePaths: null,
  stockTimes: [],
  toolDiameters: new Map(),
  selectedIssue: -1,
  shownProgram: 0, // index into header.programs; 0 = main program
  runId: 0,
  retimeId: 0,
  scrubbing: false,
  units: "inch", // display units: "inch" | "mm"
  unitsChosen: false, // the user picked units: keep them across runs
  runStart: 0,
  runTimer: 0,
  lastProgress: null,
  blockDeleteShown: "off", // block delete run shown when both are checked ("either"): "on" | "off"
};

const programView = createProgramView($("program"), { onLineClick: (line) => jumpToLine(line) });
let renderer = null;
const playback = createPlayback({ onFrame: showFrame });

let worker = null;

function startWorker() {
  worker = new Worker(new URL("./worker.js", import.meta.url), { type: "module" });
  worker.onmessage = (e) => {
    const msg = e.data;
    if (msg.kind === "progress") return msg.id === state.runId && showProgress(msg.stage, msg.fraction);
    if (msg.kind === "retime") return onRetime(msg);
    const { id, ok, header, data, error } = msg;
    if (id !== state.runId) return; // superseded
    stopRunning();
    if (!ok) return showResult(failureResult("engine failed: " + error));
    const problem = headerProblem(header);
    if (problem) return showResult(failureResult(problem));
    let decoded;
    try {
      decoded = decodeResult(header, data);
    } catch (err) {
      return showResult(failureResult("engine result could not be decoded: " + err.message));
    }
    state.engineMs = msg.engineMs;
    showResult(decoded);
  };
  worker.onerror = (e) => {
    e.preventDefault();
    stopRunning();
    showResult(failureResult("engine could not start: " + (e.message || "worker error")));
  };
}
startWorker();

// Cancel: hsim_run cannot be interrupted, so the worker is replaced. Fail closed: not verified.
function cancelRun() {
  if (!state.runTimer) return;
  worker.terminate();
  startWorker();
  state.runId += 1; // anything still in flight belongs to the old worker
  stopRunning();
  showResult(failureResult("check cancelled: the program was not verified", "cancelled"));
}
$("cancel").addEventListener("click", cancelRun);

function stopRunning() {
  clearInterval(state.runTimer);
  state.runTimer = 0;
  $("cancel").hidden = true;
  $("progress").hidden = true;
}

function showProgress(stage, fraction) {
  state.lastProgress = { stage, fraction };
  const bar = $("progress");
  bar.hidden = false;
  const known = fraction >= 0 && fraction <= 1;
  bar.classList.toggle("indeterminate", !known);
  // Overall bar: stages 1..6 share the width by kStageWeight; within a stage the fraction when known.
  let done = 0;
  for (let k = 1; k < stage; ++k) done += kStageWeight[k] || 0;
  $("progress-bar").style.width = known ? `${Math.round((done + (kStageWeight[stage] || 0) * fraction) * 100)}%` : "";
  updateRunningBanner();
}

function updateRunningBanner() {
  const p = state.lastProgress;
  const secs = (performance.now() - state.runStart) / 1000;
  const stage = p ? kStageName[p.stage] || "working" : "starting";
  const pct = p && p.fraction > 0 && p.fraction < 1 ? ` ${Math.round(p.fraction * 100)}%` : "";
  setBanner("running", "Checking…", `${stage}${pct} · ${secs.toFixed(0)} s`);
}

// ---- Inputs ----

async function readFile(file) {
  return { name: file.name, text: await file.text() };
}

function setMachine(f, runNow = true) {
  state.machine = f;
  $("machine-name").textContent = f.name;
  if (runNow) run();
}

function setJob(f, runNow = true) {
  state.job = f;
  $("job-name").textContent = f.name;
  if (runNow) run();
}

function setProgram(f, runNow = true) {
  state.program = f;
  state.result = null; // marks and the program list belong to the last run's program
  $("program-name").textContent = f.name;
  updateProgramSelect([""]);
  showProgramText(0);
  if (runNow) run();
}

function setSubprograms(files, runNow = true) {
  state.subprograms = files;
  $("subprogram-names").textContent = files.length ? files.map((f) => f.name).join(", ") : "no subprograms";
  if (runNow) run();
}

function bindPicker(id, handler, multiple = false) {
  $(id).addEventListener("change", async (e) => {
    const files = Array.from(e.target.files);
    e.target.value = "";
    if (!files.length) return;
    if (multiple) handler(await Promise.all(files.map(readFile)));
    else handler(await readFile(files[0]));
  });
}
bindPicker("open-machine", setMachine);
bindPicker("open-job", setJob);
bindPicker("open-program", setProgram);
bindPicker("open-subprograms", setSubprograms, true);

$("example").addEventListener("change", (e) => {
  const name = e.target.value;
  e.target.value = "";
  if (name) loadExample(name);
});

// Bundled examples (fixtures/hsim, fixtures/gcode and app/web/examples, copied into examples/ by
// the site build). Hand-written test data: never proof that a program is safe on the machine.
const kExamples = {
  contour: { machine: "test_vmc.machine.json", job: "vise_basic.job.json", program: "haas_simple_contour.nc" },
  peck: { machine: "test_vmc.machine.json", job: "vise_basic.job.json", program: "haas_peck_drill.nc" },
  crash: { machine: "test_vmc.machine.json", job: "vise_basic.job.json", program: "hsim_fixture_crash.nc" },
  nolength: { machine: "test_vmc.machine.json", job: "vise_basic.job.json", program: "hsim_missing_g43.nc" },
  unknown: { machine: "test_vmc.machine.json", job: "vise_basic.job.json", program: "hsim_unknown_code.nc" },
  g53: { machine: "test_vmc.machine.json", job: "vise_basic.job.json", program: "hsim_g53_offsets.nc" },
  // The shop's machine file is a placeholder: every run must say "cannot verify". The job is the
  // test machine's, so a machine mismatch is reported as well.
  placeholder: { machine: "shop_haas_vmc.machine.json", job: "vise_basic.job.json", program: "haas_simple_contour.nc" },
  // The shop's inch job template (table tool setter, every value a placeholder) on the shop machine.
  shop: { machine: "shop_haas_vmc.machine.json", job: "shop_template.job.json", program: "haas_simple_contour.nc" },
  // G187 P1 is accepted and not modelled: a note (info), still verified.
  note: { machine: "test_vmc.machine.json", job: "vise_basic.job.json", program: "haas_simple_contour.nc",
    edit: (t) => t.replace("G90 G17 G40 G49 G80 G21\n", "G90 G17 G40 G49 G80 G21\nG187 P1\n") },
  // Load tests: synthetic programs generated here (app/web/load_test.js), test data only.
  load100k: { machine: "test_vmc.machine.json", job: "vise_basic.job.json", generate: 100000 },
  load1m: { machine: "test_vmc.machine.json", job: "vise_basic.job.json", generate: 1000000 },
};

async function loadExample(name, { quiet = false } = {}) {
  const ex = kExamples[name];
  if (!ex) return;
  try {
    const get = async (file) => {
      const r = await fetch(`examples/${file}`);
      if (!r.ok) throw new Error(`${file}: HTTP ${r.status}`);
      return { name: `${file} (example)`, text: await r.text() };
    };
    const [machine, job, fetched] = await Promise.all([
      get(ex.machine),
      get(ex.job),
      ex.generate ? Promise.resolve(null) : get(ex.program),
    ]);
    let program = fetched;
    if (ex.generate) program = { name: `load test, ${ex.generate} motions (generated)`, text: largeProgram(ex.generate).text };
    else if (ex.edit) program = { name: program.name.replace(" (example)", " + edit (example)"), text: ex.edit(program.text) };
    setMachine(machine, false);
    setJob(job, false);
    setSubprograms([], false);
    setProgram(program, false);
    run();
  } catch (err) {
    if (!quiet) showResult(failureResult("could not load example: " + err));
  }
}

// ?example=crash opens a bundled example; with no parameter the dev build opens the clean
// contour so the viewer shows something (a deployed site without examples/ stays idle).
const exampleParam = new URLSearchParams(location.search).get("example");
if (exampleParam && /^[a-z0-9_]+$/.test(exampleParam)) loadExample(exampleParam);
else if (exampleParam === null) loadExample("contour", { quiet: true });

// Dropped files: .json files are sorted by their "schema" (machine or job); other files are the
// program, or subprograms when several are dropped together.
document.addEventListener("dragover", (e) => {
  e.preventDefault();
  document.body.classList.add("dropping");
});
document.addEventListener("dragleave", (e) => {
  if (!e.relatedTarget) document.body.classList.remove("dropping");
});
document.addEventListener("drop", async (e) => {
  e.preventDefault();
  document.body.classList.remove("dropping");
  const files = await Promise.all(Array.from(e.dataTransfer.files).map(readFile));
  const programs = [];
  for (const f of files) {
    if (/\.json$/i.test(f.name)) {
      let schema = "";
      try {
        schema = JSON.parse(f.text).schema || "";
      } catch {
        /* the engine reports it */
      }
      if (schema.startsWith("hsim.machine/")) setMachine(f, false);
      else setJob(f, false);
    } else {
      programs.push(f);
    }
  }
  // One NC file: the main program. Several: the one with the most lines is taken as the main
  // program unless a program is already open, the others as subprograms.
  if (programs.length === 1) setProgram(programs[0], false);
  else if (programs.length > 1) {
    if (!state.program) {
      programs.sort((a, b) => b.text.length - a.text.length);
      setProgram(programs.shift(), false);
    }
    setSubprograms(programs, false);
  }
  run();
});

// ---- Run ----

function run() {
  if (state.program == null) return;
  const missing = [!state.machine && "a machine file", !state.job && "a job file"].filter(Boolean);
  if (missing.length) {
    showResult(failureResult(`open ${missing.join(" and ")} to check this program`));
    return;
  }
  state.runId += 1;
  state.runStart = performance.now();
  state.lastProgress = null;
  clearInterval(state.runTimer);
  state.runTimer = setInterval(updateRunningBanner, 500);
  $("cancel").hidden = false;
  updateRunningBanner();
  worker.postMessage({
    type: "run",
    id: state.runId,
    machine: state.machine.text,
    job: state.job.text,
    program: state.program.text,
    subprograms: state.subprograms.map((f) => ({ name: f.name, text: f.text })),
    blockDeleteShown: state.blockDeleteShown,
  });
}

// ---- Program view (main program and subprograms) ----

function header() {
  return (state.result && state.result.header) || { programs: [""], issues: [] };
}

function programName(index) {
  return index === 0 ? "main program" : header().programs[index] || "?";
}

function programText(index) {
  if (index === 0) return state.program ? state.program.text : "";
  const name = header().programs[index];
  // The engine matched the job's subprogram files by name; find the text by O number.
  const n = name ? Number(name.slice(1)) : NaN;
  let job = null;
  try {
    job = JSON.parse(state.job.text);
  } catch {
    /* reported by the engine */
  }
  const ref = job && (job.subprograms || []).find((s) => s.number === n);
  const base = (p) => p.split(/[\\/]/).pop();
  const f = ref && state.subprograms.find((s) => base(s.name) === base(ref.path));
  return f ? f.text : "";
}

function showProgramText(index) {
  state.shownProgram = index;
  programView.setText(programText(index));
  const sel = $("program-select");
  if (sel.value !== String(index)) sel.value = String(index);
  const name = header().programs[index] || "";
  programView.setMarks(header().issues.filter((i) => (i.program || "") === name));
  programView.setAnnotations(annotationsOf(index));
}

// ---- Offset changes and G53 moves (what the engine read on a line) ----

const axesText = (v) =>
  ["X", "Y", "Z"]
    .map((a, k) => (Array.isArray(v) && Number.isFinite(v[k]) ? `${a}${len(v[k])}` : ""))
    .filter(Boolean)
    .join(" ");

function offsetChangeText(c) {
  const label = kOffsetKindLabel[c.kind] || c.kind;
  if (c.kind === "local_shift" || c.kind === "g92_shift") return `${label} now ${axesText(c.xyz)}`;
  const inc = c.incremental ? " (+)" : "";
  if (c.kind === "work_offset") return `${label} ${c.target}${inc} ${axesText(c.xyz)}`;
  return `${label} ${c.target}${inc} = ${len(c.value)}`;
}

// Map line -> annotation for program `index` (0 = main): offset changes and G53 targets.
function annotationsOf(index) {
  const out = new Map();
  if (!state.result) return out;
  const h = header();
  const name = h.programs[index] || "";
  const add = (line, text) => out.set(line, out.has(line) ? out.get(line) + " · " + text : text);
  for (const c of h.offsetChanges || []) if ((c.program || "") === name && c.line > 0) add(c.line, offsetChangeText(c));
  const r = state.result;
  const flags = arrayOf(r, "motion/flags", Uint8Array);
  const line = arrayOf(r, "motion/line", Int32Array);
  const prog = arrayOf(r, "motion/program", Int32Array);
  const mto = arrayOf(r, "motion/machineTo");
  const seen = new Set();
  for (let i = 0; i < flags.length; ++i) {
    if (!(flags[i] & 16) || Math.max(0, prog[i]) !== index || seen.has(line[i])) continue;
    seen.add(line[i]);
    add(line[i], `G53 machine ${axesText(Array.from(mto.subarray(3 * i, 3 * i + 3)))}`);
  }
  return out;
}

// The last offset change made before motion `motion` (motionIndex <= motion), or null.
function offsetChangeBefore(motion) {
  const list = header().offsetChanges || [];
  let last = null;
  for (const c of list) if (c.motionIndex <= motion) last = c;
  return last;
}

$("program-select").addEventListener("change", (e) => showProgramText(Number(e.target.value)));

function updateProgramSelect(names) {
  const sel = $("program-select");
  sel.replaceChildren(
    ...names.map((n, k) => {
      const o = document.createElement("option");
      o.value = String(k);
      o.textContent = k === 0 ? "main" : n;
      return o;
    }),
  );
  sel.hidden = names.length < 2;
}

// ---- Results ----

function setBanner(cls, title, detail) {
  const b = $("banner");
  b.className = "banner banner-" + cls;
  $("banner-title").textContent = title;
  $("banner-detail").textContent = detail;
}

function programIndexOf(name) {
  return header().programs.indexOf(name || "");
}

// Block delete "either" (revision 4): the switch position(s) an issue occurs in.
const kBlockDeleteLabel = { on: "block delete ON only", off: "block delete OFF only", both: "block delete ON and OFF" };

function issueWhere(i) {
  if (i.line > 0) return (i.program ? i.program + " " : "") + "line " + i.line;
  return i.program ? i.program : i.stage === "prerun" || i.stage === "input" ? "setup" : "program";
}

// Lengths (mm from the engine) in the display units.
const len = (v) => lengthText(v, state.units);
const lenU = (v) => (Number.isFinite(v) ? `${len(v)} ${unitSystem(state.units).length}` : "—");
const pt = (p) => pointText(p, state.units);

function textEl(tag, cls, text) {
  const e = document.createElement(tag);
  if (cls) e.className = cls;
  e.textContent = text;
  return e;
}

function el(tag, attrs = {}, ...children) {
  const e = document.createElement(tag);
  for (const [k, v] of Object.entries(attrs)) {
    if (k === "class") e.className = v;
    else e.setAttribute(k, v);
  }
  for (const c of children) if (c !== null && c !== undefined) e.append(c instanceof Node ? c : String(c));
  return e;
}

function table(headers, rows, numeric = []) {
  const t = el("table", { class: "kv" });
  t.append(el("tr", {}, ...headers.map((h, k) => el("th", numeric.includes(k) ? { class: "num" } : {}, h))));
  for (const r of rows) {
    const tr = el("tr", r.cls ? { class: r.cls } : {});
    r.cells.forEach((c, k) => tr.append(el("td", numeric.includes(k) ? { class: "num" } : {}, c)));
    t.append(tr);
  }
  return t;
}

function placeholderList(list) {
  return el("ul", {}, ...list.map((p) => el("li", {}, el("code", {}, p.field), p.note ? " · " + p.note : "")));
}

// Compact setup line and the placeholder alert above the issue list.
function showSetup(h) {
  const s = h.setup;
  const ph = (s && (s.machinePlaceholders || s.placeholders)) || [];
  const jph = (s && s.jobPlaceholders) || [];
  $("setup-info").textContent = s
    ? `Machine: ${s.machineName} (${s.machineId}) · setup ${s.setupWcs} = ${pt(s.workOffset)} · ` +
      `${(s.fixtures || []).length} fixture(s) checked for contact · units ${unitSystem(state.units).length}`
    : "";
  const box = $("placeholders");
  box.hidden = ph.length + jph.length === 0;
  box.replaceChildren();
  if (ph.length + jph.length) {
    box.append(
      el("strong", {}, "PLACEHOLDER values. "),
      `${ph.length} in the machine file, ${jph.length} in the job file are not measurements yet, so ` +
        "hsim cannot verify any program with them (listed under Setup).",
    );
  }
  showSetupPanel(h);
}

// Setup panel: units, tool length reference, tolerance, work offsets, tool table, placeholders.
function showSetupPanel(h) {
  const s = h.setup;
  const panel = $("setup-panel");
  panel.replaceChildren();
  if (!s) {
    panel.append("The setup files could not be read (see the issues).");
    return;
  }
  const sys = unitSystem(state.units);
  const jobUnits = state.job ? jobUnitsOf(state.job.text) : "";
  panel.append(
    el("div", {}, `Machine ${s.machineName} (${s.machineId}); control in ${s.controlUnits || "?"} (Setting 9).`),
    el("div", {}, `Job file in ${jobUnits || "?"}` + (jobUnits === "inch" ? " (converted to mm at load by the engine)" : "") +
      `; shown in ${sys.length}.` + (s.jobDescription ? " " + s.jobDescription : "")),
  );
  // Tool length reference.
  const ref = s.lengthReference;
  if (ref) {
    panel.append(el("h4", {}, "Tool length reference"));
    panel.append(
      el("div", {}, ref.kind === "table_setter"
        ? `Table tool setter: setter top at machine Z ${lenU(ref.setterTopZ)}. Each H is the machine Z reading on the setter, ` +
          `so H = setter Z + gauge length; G54 Z is measured from the setter top.`
        : ref.kind === "reference_tool"
        ? `Reference tool T${ref.referenceTool} (Haimer at zero-zero, length ${lenU(ref.referenceGaugeLength)}) has H = 0. ` +
          `Every other H is that tool's length minus the reference length (touched off on the setter by macro); ` +
          `G54 Z is set with the reference tool on the part.`
        : "Tool length: each H is the tool's gauge-line-to-tip length (presetter or typed in)."),
      el("div", {}, `Length check tolerance ±${lenU(s.lengthCheckTolerance)} (H − S against each tool's gauge length).`),
    );
  }
  // Work offsets.
  const wo = s.workOffsets || [];
  if (wo.length) {
    panel.append(el("h4", {}, `Work offsets (machine coordinates, ${sys.length})`));
    panel.append(table(["", "X", "Y", "Z"], wo.map((w) => ({ cells: [w.code, len(w.value[0]), len(w.value[1]), len(w.value[2])] })), [1, 2, 3]));
  }
  // Tool table.
  const tt = s.toolTable || [];
  if (tt.length) {
    const used = new Set();
    const tl = arrayOf(state.result, "motion/tool", Int32Array);
    for (let i = 0; i < tl.length; ++i) used.add(tl[i]);
    const S = ref ? ref.offset || 0 : 0;
    panel.append(el("h4", {}, `Tools (${sys.length}; S = ${len(S)}; greyed: not used by this program)`));
    panel.append(
      table(
        ["T", "H", "H value", "D", "D value", "gauge L", "H − S", "H − S − L", ""],
        tt.map((t) => ({
          cls: (t.lengthMismatch ? "tool-mismatch" : "") + (used.has(t.number) ? "" : " unused"),
          cells: [
            `T${t.number}`,
            `H${t.hRegister}`,
            len(t.hTotal),
            `D${t.dRegister}`,
            len(t.dTotal),
            len(t.gaugeLength),
            len(t.impliedLength),
            len(t.lengthDifference),
            t.lengthMismatch === true ? "MISMATCH" : t.lengthMismatch === null || t.lengthMismatch === undefined ? "H not set" : "ok",
          ],
        })),
        [2, 4, 5, 6, 7],
      ),
    );
    panel.append(el("div", {}, "H register: the tool entry's, else H = T. The pre-run check (tool length mismatch) decides; this table repeats it for reading."));
    for (const t of tt) if (t.description) panel.append(el("div", {}, `T${t.number}: ${t.description} · Ø${lenU(t.diameter)} · stick-out ${lenU(t.stickOut)}`));
  }
  // Placeholders.
  const ph = s.machinePlaceholders || s.placeholders || [];
  const jph = s.jobPlaceholders || [];
  panel.append(el("h4", {}, `Placeholders: machine file (${ph.length})`));
  panel.append(ph.length ? placeholderList(ph) : el("div", {}, "none"));
  panel.append(el("h4", {}, `Placeholders: job file (${jph.length})`));
  panel.append(jph.length ? placeholderList(jph) : el("div", {}, "none"));
}

const kBreakdown = [
  ["cutting", "Cutting (G01/G02/G03)"],
  ["rapid", "Rapid (G00, G28)"],
  ["toolChange", "Tool change"],
  ["dwell", "Dwell (G04)"],
  ["other", "Other (spindle, coolant, stops)"],
];

// Cycle time panel (V8 estimate).
function showCycleTime(h) {
  const box = $("cycle-time");
  box.replaceChildren();
  const c = h.cycleTime;
  const overrides = (h.apiRevision || 0) >= 1 && c && c.available;
  $("rapid-override").disabled = !overrides;
  $("feed-override").disabled = !overrides;
  if (!c) {
    $("cycle-total").textContent = "";
    box.append(h.motionCount ? "This engine gives no cycle-time estimate." : "No motions: nothing to estimate.");
    return;
  }
  if (!c.available) {
    $("cycle-total").textContent = "not available";
    box.append(el("div", {}, "Cycle time not available: " + (c.error || "unknown reason")));
  } else {
    const ovr = c.rapidOverride !== 1 || c.feedOverride !== 1 ? ` (rapid ${Math.round(c.rapidOverride * 100)}%, feed ${Math.round(c.feedOverride * 100)}%)` : "";
    $("cycle-total").textContent = durationText(c.totalSeconds) + ovr;
    box.append(
      table(["", "time", "share"], kBreakdown.map(([k, label]) => ({
        cells: [label, durationText(c.breakdown[k]), c.totalSeconds > 0 ? `${Math.round((c.breakdown[k] / c.totalSeconds) * 100)}%` : ""],
      })).concat([{ cells: ["Total", durationText(c.totalSeconds), ""] }]), [1, 2]),
    );
    if ((c.perTool || []).length) {
      box.append(el("h4", {}, "Per tool (a tool change counts toward the incoming tool)"));
      box.append(table(["Tool", "total", "cutting", "rapid", "change"], c.perTool.map((t) => ({
        cells: [`T${t.tool}`, durationText(t.totalSeconds), durationText(t.breakdown.cutting), durationText(t.breakdown.rapid), durationText(t.breakdown.toolChange)],
      })), [1, 2, 3, 4]));
    }
    box.append(el("div", {}, `${c.toolChanges} tool change(s), ${c.programStops} M00, ${c.optionalStops} M01 (counted as zero unless set).`));
    const stubs = c.stubsUsed || [];
    if (stubs.length) {
      box.append(el("h4", { class: "stub" }, `Estimate uses ${stubs.length} placeholder value(s) (not measured on the shop's machine)`));
      box.append(el("ul", {}, ...stubs.map((x) => el("li", { class: "stub" }, `estimate uses placeholder ${x.field} = ${x.value} ${x.unit}`, x.note ? ` · ${x.note}` : ""))));
    }
  }
  const runs = (h.blockDelete && h.blockDelete.runs) || [];
  if (runs.length > 1) {
    const text = runs.map((r) => `block delete ${r.position.toUpperCase()}: ${Number.isFinite(r.cycleSeconds) ? durationText(r.cycleSeconds) : "not available"}`).join(" · ");
    const same = runs.every((r) => r.cycleSeconds === runs[0].cycleSeconds);
    box.append(el("div", {}, `${same ? "Same in both switch positions" : "Both switch positions"} (at 100 %): ${text}. This panel and the playback: block delete ${h.blockDelete.shown.toUpperCase()}.`));
  }
  if ((c.notes || []).length) {
    box.append(el("h4", {}, "Notes"));
    box.append(el("ul", {}, ...c.notes.map((n) => el("li", {}, n))));
  }
  box.append(el("div", {}, "Estimate only: it does not decide whether a program is safe. " + (state.engineMs ? `Check took ${(state.engineMs / 1000).toFixed(2)} s.` : "")));
}

function showList(id, items) {
  $(id).replaceChildren(...items.map((a) => textEl("li", "", a)));
}

async function showResult(result) {
  state.result = result;
  state.selectedIssue = -1;
  const h = result.header;
  if (!state.unitsChosen) {
    state.units = defaultSystem(state.job ? jobUnitsOf(state.job.text) : "", h.setup && h.setup.controlUnits);
    $("units").value = state.units;
  }
  // Only the exact engine status "verified" is shown as verified.
  const cls = h.status === "verified" ? "verified" : h.status === "issues found" ? "issues" : "cannot";
  const cancelled = h.status === "cannot verify" && h.issues.length === 1 && h.issues[0].kind === "cancelled";
  const title =
    h.status === "verified" ? "Verified" : h.status === "issues found" ? "Problems found" : cancelled ? "Cancelled: not verified" : "Cannot verify";
  const firstCv = h.issues.find((i) => severityOf(i) === "cannot_verify" && i.line > 0);
  const detail = (h.summary || "") + (cls === "cannot" && firstCv ? ` · first at ${issueWhere(firstCv)}` : "");
  setBanner(cls, title, detail);
  showSetup(h);
  showCycleTime(h);
  showList("assumptions", h.assumptions || []);
  showList("display-notes", h.displayNotes || []);
  $("display-notes-box").hidden = !(h.displayNotes || []).length;

  showIssues(h);
  showBlockDeleteView(h);
  updateProgramSelect(h.programs || [""]);
  showProgramText(0);

  loadPlayback(result);
  if (!renderer) {
    try {
      renderer = await loadRenderer($("viewport"));
      applyToggles();
    } catch (err) {
      $("viewport").textContent = "3D view unavailable: " + err;
    }
  }
  if (renderer) {
    renderer.setScene({
      stock: h.stock || null,
      path: state.path,
      machine: machineScene(result),
      machinePaths: h.machine && h.machine.drawn ? state.machinePaths : null,
    });
    showMarkers();
    renderer.setHighlight([]);
  }
  // Show the whole run after a check, or the first problem; press Play to watch from the start.
  const firstProblem = h.issues.findIndex((i) => severityOf(i) !== "warning" && severityOf(i) !== "info" && Number.isFinite(i.time));
  if (firstProblem >= 0) selectIssue(firstProblem);
  else playback.seekEnd();
  if (renderer) renderer.frameAll();
  // Overrides other than 100 % apply to the new run too.
  if ($("rapid-override").value !== "100" || $("feed-override").value !== "100") requestRetime();
}

// Block delete "either" with "/" lines: both positions were checked; the playback shows one. The
// toggle runs the check again showing the other (same status and issues; display only).
function showBlockDeleteView(h) {
  const bd = h.blockDelete;
  const both = !!(bd && bd.runs && bd.runs.length > 1);
  $("block-delete-view-box").hidden = !both;
  if (both) $("block-delete-view").value = bd.shown;
}
$("block-delete-view").addEventListener("change", (e) => {
  state.blockDeleteShown = e.target.value === "on" ? "on" : "off";
  run();
});

// Path, timeline and playback clock of a (possibly re-timed) result.
function loadPlayback(result) {
  const h = result.header;
  state.path = buildPath(result);
  state.timeline = createTimeline(result);
  state.machinePaths = createMachinePaths(result);
  state.stockTimes = (h.stockSnapshots || []).map((s) => (Number.isFinite(s.time) ? s.time : 0));
  state.toolDiameters = new Map((h.tools || []).map((t) => [t.number, t.diameter]));
  playback.load(result, state.path);
}

function showIssues(h) {
  const issues = h.issues;
  const counts = { error: 0, warning: 0, cannot_verify: 0, info: 0 };
  for (const i of issues) counts[severityOf(i)] += 1;
  $("issue-count").textContent = String(issues.length - counts.info);
  $("issue-breakdown").textContent = issues.length
    ? `${counts.error} error · ${counts.warning} warning · ${counts.cannot_verify} cannot verify` + (counts.info ? ` · ${counts.info} note` : "")
    : "";
  // Very long lists: the first entries are shown (the program view marks every line).
  const kMaxListed = 2000;
  const listed = issues.slice(0, kMaxListed);
  $("issues").replaceChildren(
    ...listed.map((i, k) => {
      const sev = severityOf(i);
      const li = document.createElement("li");
      li.className = "issue issue-" + sev + (i.kind === "near_miss" ? " issue-near" : "");
      li.dataset.index = String(k);
      li.append(
        textEl(
          "div",
          "issue-head",
          `${kSeverityLabel[sev]} · ${kKindLabel[i.kind] || i.kind} · ${issueWhere(i)} · ${kStageLabel[i.stage] || i.stage || ""}` +
            (kBlockDeleteLabel[i.blockDelete] ? ` · ${kBlockDeleteLabel[i.blockDelete]}` : ""),
        ),
        textEl("div", "", i.message),
      );
      const facts = [];
      if (i.bodies && i.bodies.length) facts.push("bodies: " + i.bodies.join(" / "));
      if (i.axes && Object.keys(i.axes).length)
        facts.push("machine " + Object.entries(i.axes).map(([a, v]) => `${a}${len(v)}`).join(" "));
      if (i.positionKind === "contact" && i.contact && Array.isArray(i.contact.work))
        facts.push(`contact at work ${pt(i.contact.work)}`);
      else if (Array.isArray(i.positionWcs)) facts.push(`tool tip at work ${pt(i.positionWcs)}`);
      if (i.workOffset) facts.push(`${i.workOffset} ${pt(i.workOffsetValue)}`);
      if (i.tool) facts.push(`T${i.tool}` + (i.lengthOffset >= 0 ? ` H${i.lengthOffset}=${len(i.lengthOffsetValue)}` : " no H"));
      if (i.kind === "near_miss" && Number.isFinite(i.distance)) facts.push(`clearance ${lenU(i.distance)}`);
      if (Number.isFinite(i.value) && i.axis) facts.push(`${i.axis} ${len(i.value)} (limit ${len(i.limit)})`);
      const bd = h.blockDelete;
      if (bd && (i.blockDelete === "on" || i.blockDelete === "off") && i.blockDelete !== bd.shown)
        facts.push(`not in the playback shown (block delete ${bd.shown.toUpperCase()}): switch the playback to block delete ${i.blockDelete.toUpperCase()} to see it`);
      if (facts.length) li.append(textEl("div", "issue-offset", facts.join(" · ")));
      li.addEventListener("click", () => selectIssue(k));
      return li;
    }),
  );
  if (issues.length > kMaxListed) $("issues").append(textEl("li", "issue", `… and ${issues.length - kMaxListed} more (marked in the program)`));
}

// ---- Overrides: re-estimate the cycle time in the worker (no new simulation) ----

function requestRetime() {
  const h = header();
  if (!state.result || !h.cycleTime || !h.cycleTime.available || (h.apiRevision || 0) < 1) return;
  state.retimeId += 1;
  worker.postMessage({
    type: "retime",
    id: state.retimeId,
    runId: state.runId,
    rapid: Number($("rapid-override").value),
    feed: Number($("feed-override").value),
  });
  state.retimeFor = state.runId;
}

function onRetime(msg) {
  if (msg.id !== state.retimeId || state.retimeFor !== state.runId || !state.result) return; // stale
  let next;
  try {
    if (!msg.ok) throw new Error(msg.error);
    next = applyRetime(state.result, decodeResult(msg.header, msg.data));
  } catch (err) {
    // Fail closed for the estimate: keep the old times and say why.
    $("cycle-total").textContent = "override not applied: " + err.message;
    return;
  }
  const at = playback.time / Math.max(1e-9, playback.total);
  state.result = next;
  showCycleTime(next.header);
  loadPlayback(next); // same geometry, new times: the renderer's scene stays
  playback.seekTime(at * playback.total);
}
$("rapid-override").addEventListener("change", requestRetime);
$("feed-override").addEventListener("change", requestRetime);

$("units").addEventListener("change", (e) => {
  state.units = e.target.value === "mm" ? "mm" : "inch";
  state.unitsChosen = true;
  if (!state.result) return;
  showSetup(state.result.header);
  showIssues(state.result.header);
  programView.setAnnotations(annotationsOf(state.shownProgram));
  for (const li of $("issues").children) li.classList.toggle("issue-selected", Number(li.dataset.index) === state.selectedIssue);
  playback.seekTime(playback.time);
});

// Machine scene for the renderer, or null when the engine did not place the machine.
function machineScene(result) {
  const h = result.header;
  const m = h.machine;
  if (!m || !m.drawn) return null;
  const bodies = [];
  for (const b of h.bodies || []) {
    const mesh = meshOf(result, b.mesh);
    if (mesh) bodies.push({ name: b.name, kind: b.kind, subKind: b.subKind, link: b.link, ...mesh });
  }
  const tools = new Map();
  for (const t of h.tools || []) {
    const parts = [];
    for (const p of t.parts || []) {
      const mesh = meshOf(result, p.mesh);
      if (mesh) parts.push({ part: p.part, ...mesh });
    }
    tools.set(t.number, parts);
  }
  const stocks = (h.stockSnapshots || []).map((s) => meshOf(result, s.mesh) || { positions: new Float32Array(0), indices: new Uint32Array(0) });
  return { links: m.links, workpieceLink: m.workpieceLink, spindleLink: m.spindle && m.spindle.link, bodies, tools, stocks };
}

function showMarkers() {
  if (!renderer) return;
  const list = [];
  header().issues.forEach((i, k) => {
    if (!Array.isArray(i.position)) return;
    list.push({ position: i.position, severity: severityOf(i), nearMiss: i.kind === "near_miss", selected: k === state.selectedIssue });
  });
  renderer.setIssueMarkers(list);
}

function selectIssue(k) {
  const issues = header().issues;
  if (k < 0 || k >= issues.length) return;
  state.selectedIssue = k;
  const i = issues[k];
  for (const li of $("issues").children) li.classList.toggle("issue-selected", Number(li.dataset.index) === k);
  $("issues").children[k]?.scrollIntoView({ block: "nearest" });
  const prog = programIndexOf(i.program);
  if (Number.isFinite(i.time)) playback.seekTime(i.time);
  else if (i.line > 0 && prog >= 0) playback.jumpToLine(i.line, prog);
  if (i.line > 0 && prog >= 0) {
    if (prog !== state.shownProgram) showProgramText(prog);
    programView.setCurrent(i.line);
  }
  if (renderer) {
    renderer.setHighlight(i.bodies || []);
    showMarkers();
  }
}

function jumpToLine(line, program = state.shownProgram) {
  if (program < 0) return;
  if (program !== state.shownProgram) showProgramText(program);
  if (state.result) playback.jumpToLine(line, program);
  programView.setCurrent(line); // exact line even if it has no motion
}

// ---- Frame ----

function stockIndexAt(time) {
  let k = 0;
  for (let i = 0; i < state.stockTimes.length; ++i) if (state.stockTimes[i] <= time + 1e-9) k = i;
  return k;
}

function showFrame({ time, total, playing, motion }) {
  $("play").textContent = playing ? "Pause" : "Play";
  $("clock").textContent = `${durationText(time)} / ${durationText(total)}`;
  if (!state.scrubbing) $("scrub").value = String(total > 0 ? Math.round((time / total) * 10000) : 0);
  if (!state.path || !state.result) return;
  const s = stateAt(state.path, time);
  const r = state.result;
  const sample = sampleTimeline(state.timeline, time);
  const h = r.header;
  if (renderer) {
    const tool = sample.segment >= 0 ? sample.tool : 0;
    renderer.setProgress({
      segments: s.segments,
      partial: s.partial,
      tool: s.tool,
      toolDiameter: state.toolDiameters.get(tool || (motion >= 0 ? arrayOf(r, "motion/tool", Int32Array)[motion] : 0)) || 0,
      machinePathCount: machinePathsUntil(state.machinePaths, time),
    });
    if (h.machine && h.machine.drawn) {
      renderer.setPose({
        linkOffsets: linkOffsets(h.machine.links, jointMap(sample.joints)),
        tool,
        stockIndex: stockIndexAt(time),
      });
    }
  }
  if (motion >= 0) {
    const prog = Math.max(0, arrayOf(r, "motion/program", Int32Array)[motion]);
    if (prog !== state.shownProgram) showProgramText(prog);
    programView.setCurrent(arrayOf(r, "motion/line", Int32Array)[motion], true);
  }
  const parts = [];
  if (sample.kind === TimelineKind.TOOL_CHANGE_MOVE || sample.kind === TimelineKind.TOOL_SWAP) {
    parts.push(kSegmentName[sample.kind] + ` · T${sample.tool}`);
  } else if (motion >= 0) {
    const prog = arrayOf(r, "motion/program", Int32Array)[motion];
    const flags = arrayOf(r, "motion/flags", Uint8Array)[motion];
    const feed = arrayOf(r, "motion/feed")[motion];
    const rpm = arrayOf(r, "motion/rpm")[motion];
    parts.push(
      `${prog > 0 ? programName(prog) + " " : ""}line ${arrayOf(r, "motion/line", Int32Array)[motion]}`,
      `${kMotionName[arrayOf(r, "motion/kind", Uint8Array)[motion]] || "?"}${flags & 2 ? " (cycle)" : ""}`,
      `T${arrayOf(r, "motion/tool", Int32Array)[motion]}`,
      `F ${feedText(feed, state.units)}`,
      `S ${rpm > 0 && flags & 8 ? rpm.toFixed(0) : "off"}`,
    );
    const hreg = arrayOf(r, "motion/hRegister", Int32Array);
    if (hreg.length > motion) parts.push(flags & 32 ? `G43 H${hreg[motion]}` : "G49");
    if (flags & 16) {
      const mto = arrayOf(r, "motion/machineTo");
      parts.push(`G53 machine ${axesText(Array.from(mto.subarray(3 * motion, 3 * motion + 3)))}`);
    }
    const shift = arrayOf(r, "motion/localShift");
    if (shift.length >= 3 * motion + 3) {
      const s3 = Array.from(shift.subarray(3 * motion, 3 * motion + 3));
      if (s3.some((v) => v !== 0)) parts.push(`shift ${axesText(s3)}`);
    }
    const oc = offsetChangeBefore(motion);
    if (oc) parts.push(`last offset change: ${oc.program ? oc.program + " " : ""}line ${oc.line} ${offsetChangeText(oc)}`);
  }
  const w = s.toolWcs;
  if (w) parts.push(`work ${pt(w)}`);
  if (h.machine && h.machine.drawn) parts.push(`machine ${pt(sample.joints)}`);
  parts.push(unitSystem(state.units).length);
  parts.push(`motion ${motion + 1}/${state.path.motionCount}`);
  $("readout").textContent = parts.join(" · ");
}

// ---- Controls ----

$("play").addEventListener("click", () => playback.toggle());
$("step").addEventListener("click", () => playback.stepForward());
$("back").addEventListener("click", () => playback.stepBack());
$("rewind").addEventListener("click", () => playback.reset());
$("frame").addEventListener("click", () => renderer && renderer.frameAll());
$("speed").addEventListener("change", (e) => {
  const v = e.target.value;
  playback.setSpeed(v === "max" ? "max" : Number(v));
});
playback.setSpeed(Number($("speed").value));
$("scrub").addEventListener("input", (e) => {
  state.scrubbing = true;
  playback.seekTime((Number(e.target.value) / 10000) * playback.total);
});
$("scrub").addEventListener("change", () => {
  state.scrubbing = false;
});

function stepIssue(dir) {
  const n = header().issues.length;
  if (!n) return;
  const k = state.selectedIssue < 0 ? (dir > 0 ? 0 : n - 1) : (state.selectedIssue + dir + n) % n;
  selectIssue(k);
}
$("next-issue").addEventListener("click", () => stepIssue(1));
$("prev-issue").addEventListener("click", () => stepIssue(-1));

function applyToggles() {
  if (!renderer) return;
  renderer.setVisibility({
    machine: $("show-machine").checked,
    fixtures: $("show-fixtures").checked,
    stock: $("show-stock").checked,
    path: $("show-path").checked,
    tool: $("show-tool").checked,
  });
}
for (const id of ["show-machine", "show-fixtures", "show-stock", "show-path", "show-tool"]) $(id).addEventListener("change", applyToggles);

$("about-open").addEventListener("click", () => $("about").showModal());

// ---- Setup editor ----

// The engine's readers for the editor (hsim_validate_setup), in a worker started on first use.
let editorWorker = null;
let editorRequest = 0;
const editorPending = new Map();
function editorCall(message) {
  if (!editorWorker) {
    editorWorker = new Worker(new URL("./worker.js", import.meta.url), { type: "module" });
    editorWorker.onmessage = (e) => {
      const p = editorPending.get(e.data.id);
      if (!p) return;
      editorPending.delete(e.data.id);
      if (e.data.ok) p.resolve(e.data.result);
      else p.reject(new Error(e.data.error));
    };
    editorWorker.onerror = (e) => {
      e.preventDefault();
      for (const p of editorPending.values()) p.reject(new Error(e.message || "worker error"));
      editorPending.clear();
      editorWorker = null;
    };
  }
  const id = ++editorRequest;
  return new Promise((resolve, reject) => {
    editorPending.set(id, { resolve, reject });
    editorWorker.postMessage({ ...message, id });
  });
}
function validateSetup(machine, job) { return editorCall({ type: "validate", machine, job }); }
// A version 3 file as version 4 (hsim_convert_setup): only the setup editor's download asks.
function convertSetup(text) { return editorCall({ type: "convert", text }); }

const setupEditor = createSetupEditorView({
  dialog: $("editor"),
  getFiles: () => ({ machine: state.machine, job: state.job }),
  validate: validateSetup,
  convert: convertSetup,
  onUse: ({ machine, job }) => {
    setMachine(machine, false);
    setJob(job, false);
    run();
  },
});
$("editor-open").addEventListener("click", () => setupEditor.open());

// Offset pages (offset_page_view.js): the TOOL OFFSET and WORK ZERO OFFSET pages as a table that
// writes the job file's offsets.
const offsetPages = createOffsetPageView({
  dialog: $("offsets"),
  getFiles: () => ({ machine: state.machine, job: state.job }),
  validate: validateSetup,
  onUse: ({ machine, job }) => {
    setMachine(machine, false);
    setJob(job, false);
    run();
  },
});
$("offsets-open").addEventListener("click", () => offsetPages.open());
$("editor-offsets").addEventListener("click", () => {
  $("editor").close();
  offsetPages.open();
});
$("checklist-open").addEventListener("click", () => setupEditor.printChecklist());

document.addEventListener("keydown", (e) => {
  if (e.target.tagName === "INPUT" || e.target.tagName === "SELECT" || $("about").open || $("editor").open || $("offsets").open) return;
  if (e.key === " ") { e.preventDefault(); playback.toggle(); }
  else if (e.key === "ArrowRight") playback.stepForward();
  else if (e.key === "ArrowLeft") playback.stepBack();
  else if (e.key === "Home") playback.reset();
  else if (e.key === "n" || e.key === "N") stepIssue(1);
  else if (e.key === "p" || e.key === "P") stepIssue(-1);
});
