// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
//
// hsim web app: wires the file inputs (machine file, job file, program, subprograms), the engine worker, the program view, playback, the issue
// list, and the renderer. Everything runs locally; files are read with the File API and never
// uploaded.
//
// Fail closed in the UI too: the banner is green only when the engine returned exactly
// "verified". A worker failure, an unreadable result, or an unknown status shows "cannot verify".
import { buildPath, stateAt } from "./path_model.js";
import { createPlayback } from "./playback.js";
import { createProgramView } from "./program_view.js";
import { loadRenderer } from "./renderer.js";

const $ = (id) => document.getElementById(id);
const kApiVersion = 2; // app/core_api/web/hsim_api.h HSIM_API_VERSION
const kStatuses = new Set(["verified", "issues found", "cannot verify"]);
const kSeverityLabel = { error: "Error", cannot_verify: "Cannot verify", warning: "Warning" };
const kMotionName = ["rapid", "feed", "arc", "home"];

const state = {
  machine: null, // {name, text}
  job: null,
  program: null,
  subprograms: [], // [{name, text}]
  toolDiameters: new Map(),
  result: null,
  path: null,
  shownProgram: 0, // index into result.programs; 0 = main program
  runId: 0,
};

const programView = createProgramView($("program"), { onLineClick: (line) => jumpToLine(line) });
let renderer = null;
const playback = createPlayback({ onFrame: showFrame });

const worker = new Worker(new URL("./worker.js", import.meta.url), { type: "module" });
worker.onmessage = (e) => {
  const { id, ok, result, error } = e.data;
  if (id !== state.runId) return; // superseded
  if (!ok) return showResult(failure("engine failed: " + error));
  if (!result || !kStatuses.has(result.status)) return showResult(failure("unreadable engine result"));
  if (result.apiVersion !== kApiVersion) return showResult(failure(`engine API version ${result.apiVersion}, app expects ${kApiVersion}`));
  showResult(result);
};
worker.onerror = (e) => {
  e.preventDefault();
  showResult(failure("engine could not start: " + (e.message || "worker error")));
};

function failure(message) {
  return {
    status: "cannot verify",
    summary: message,
    programs: [""],
    motions: [],
    issues: [{ stage: "input", kind: "engine", severity: "cannot_verify", program: "", line: 0, message }],
    assumptions: [],
  };
}

// ---- Inputs ----

async function readFile(file) {
  return { name: file.name, text: await file.text() };
}

function setMachine(f) {
  state.machine = f;
  $("machine-name").textContent = f.name;
  run();
}

function setJob(f) {
  state.job = f;
  $("job-name").textContent = f.name;
  state.toolDiameters = new Map();
  try {
    // Display only (tool size in the viewer); the engine validates the job file itself.
    for (const t of JSON.parse(f.text).tool_library.tools || []) state.toolDiameters.set(t.number, t.cutter.diameter);
  } catch {
    /* the engine reports the error */
  }
  run();
}

function setProgram(f) {
  state.program = f;
  state.result = null; // marks and the program list belong to the last run's program
  $("program-name").textContent = f.name;
  updateProgramSelect({ programs: [""] });
  showProgramText(0);
  run();
}

function setSubprograms(files) {
  state.subprograms = files;
  $("subprogram-names").textContent = files.length ? files.map((f) => f.name).join(", ") : "no subprograms";
  run();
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

// Bundled examples (fixtures/hsim and fixtures/gcode, copied into examples/ by the site build).
const kExamples = {
  contour: { machine: "test_vmc.machine.json", job: "vise_basic.job.json", program: "haas_simple_contour.nc" },
  peck: { machine: "test_vmc.machine.json", job: "vise_basic.job.json", program: "haas_peck_drill.nc" },
  // The shop's machine file is a placeholder: every run must say "cannot verify". The job is the
  // test machine's, so a machine mismatch is reported as well.
  placeholder: { machine: "shop_haas_vmc.machine.json", job: "vise_basic.job.json", program: "haas_simple_contour.nc" },
};

async function loadExample(name) {
  const ex = kExamples[name];
  if (!ex) return;
  try {
    const get = async (file) => {
      const r = await fetch(`examples/${file}`);
      if (!r.ok) throw new Error(`${file}: HTTP ${r.status}`);
      return { name: `${file} (example)`, text: await r.text() };
    };
    const [machine, job, program] = await Promise.all([get(ex.machine), get(ex.job), get(ex.program)]);
    state.program = null; // one run with all three files, not three runs
    setMachine(machine);
    setJob(job);
    setSubprograms([]);
    setProgram(program);
  } catch (err) {
    showResult(failure("could not load example: " + err));
  }
}

// ?example=contour opens a bundled example (handy for a quick check of a new install).
const exampleParam = new URLSearchParams(location.search).get("example");
if (exampleParam && /^[a-z0-9_]+$/.test(exampleParam)) loadExample(exampleParam);

// Dropped files: .json files are sorted by their "schema" (machine or job); other files are the
// program, or subprograms when several are dropped together with a program already open.
document.addEventListener("dragover", (e) => e.preventDefault());
document.addEventListener("drop", async (e) => {
  e.preventDefault();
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
      if (schema.startsWith("hsim.machine/")) setMachine(f);
      else setJob(f);
    } else {
      programs.push(f);
    }
  }
  if (programs.length === 1) setProgram(programs[0]);
  else if (programs.length > 1) setSubprograms(programs);
});

// ---- Run ----

function run() {
  if (state.program == null) return;
  const missing = [!state.machine && "a machine file", !state.job && "a job file"].filter(Boolean);
  if (missing.length) {
    showResult(failure(`open ${missing.join(" and ")} to check this program`));
    return;
  }
  state.runId += 1;
  setBanner("running", "Checking…", "");
  worker.postMessage({
    id: state.runId,
    machine: state.machine.text,
    job: state.job.text,
    program: state.program.text,
    subprograms: state.subprograms.map((f) => ({ name: f.name, text: f.text })),
  });
}

// ---- Program view (main program and subprograms) ----

function programName(index) {
  const names = (state.result && state.result.programs) || [""];
  return index === 0 ? "main program" : names[index] || "?";
}

function programText(index) {
  if (index === 0) return state.program ? state.program.text : "";
  const name = ((state.result && state.result.programs) || [])[index];
  // The engine matched the job's subprogram files by name; find the text by O number.
  const n = name ? Number(name.slice(1)) : NaN;
  const job = (() => {
    try {
      return JSON.parse(state.job.text);
    } catch {
      return null;
    }
  })();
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
  const issues = (state.result && state.result.issues) || [];
  const name = ((state.result && state.result.programs) || [""])[index] || "";
  programView.setMarks(issues.filter((i) => (i.program || "") === name));
}

$("program-select").addEventListener("change", (e) => showProgramText(Number(e.target.value)));

function updateProgramSelect(result) {
  const sel = $("program-select");
  const names = result.programs || [""];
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

// Index into result.programs of an issue's program ("" = main), or -1 if it has none listed.
function programIndexOf(result, name) {
  return (result.programs || [""]).indexOf(name || "");
}

function issuePosition(result, issue) {
  const prog = programIndexOf(result, issue.program);
  for (const m of result.motions) {
    if (m[1] !== issue.line || (m[16] ?? 0) !== prog) continue;
    if ([m[7], m[8], m[9]].every(Number.isFinite)) return [m[7], m[8], m[9]];
    if ([m[4], m[5], m[6]].every(Number.isFinite)) return [m[4], m[5], m[6]];
  }
  return null;
}

function issueWhere(i) {
  if (i.line > 0) return (i.program ? i.program + " " : "") + "line " + i.line;
  return i.program ? i.program : i.stage === "prerun" || i.stage === "input" ? "setup" : "program";
}

const kStageLabel = { input: "files", prerun: "pre-run", simulation: "simulation" };

function showSetup(result) {
  const s = result.setup;
  $("setup-info").textContent = s
    ? `Machine: ${s.machineName} (${s.machineId}) · setup ${s.setupWcs} = ${(s.workOffset || []).join(", ")} · ` +
      `${(s.fixtures || []).length} fixture(s) in the job (not checked yet, see below)`
    : "";
  const ph = (s && s.placeholders) || [];
  $("placeholders").hidden = ph.length === 0;
  $("placeholder-list").replaceChildren(
    ...ph.map((p) => {
      const li = document.createElement("li");
      const code = document.createElement("code");
      code.textContent = p.field;
      li.append(code, document.createTextNode(p.note ? " · " + p.note : ""));
      return li;
    }),
  );
}

async function showResult(result) {
  state.result = result;
  const cls = result.status === "verified" ? "verified" : result.status === "issues found" ? "issues" : "cannot";
  const title = result.status === "verified" ? "Verified" : result.status === "issues found" ? "Issues found" : "Cannot verify";
  setBanner(cls, title, result.summary || "");
  showSetup(result);

  const assumptions = $("assumptions");
  assumptions.replaceChildren(
    ...(result.assumptions || []).map((a) => {
      const li = document.createElement("li");
      li.textContent = a;
      return li;
    }),
  );

  const list = $("issues");
  const issues = result.issues || [];
  $("issue-count").textContent = String(issues.length);
  list.replaceChildren(
    ...issues.map((i) => {
      const li = document.createElement("li");
      li.className = "issue issue-" + i.severity;
      const head = document.createElement("div");
      head.className = "issue-head";
      head.textContent =
        `${kSeverityLabel[i.severity] || i.severity} · ${kStageLabel[i.stage] || i.stage || ""} · ` +
        `${issueWhere(i)} · ${i.kind}`;
      const msg = document.createElement("div");
      msg.textContent = i.message;
      li.append(head, msg);
      if (i.line > 0) li.addEventListener("click", () => jumpToLine(i.line, programIndexOf(result, i.program)));
      return li;
    }),
  );
  updateProgramSelect(result);
  showProgramText(0);

  state.path = buildPath(result);
  if (!renderer) {
    try {
      renderer = await loadRenderer($("viewport"));
    } catch (err) {
      $("viewport").textContent = "3D view unavailable: " + err;
    }
  }
  if (renderer) {
    renderer.setScene({ stock: result.stock || null, path: state.path });
    renderer.setIssueMarkers(
      issues
        .filter((i) => i.line > 0)
        .map((i) => ({ position: issuePosition(result, i), severity: i.severity }))
        .filter((m) => m.position),
    );
    renderer.frameAll();
  }
  playback.load(result, state.path);
  // Show the whole backplot after a run; press Play to watch it cut from the start.
  playback.seekEnd();
}

function jumpToLine(line, program = state.shownProgram) {
  if (program < 0) return;
  if (program !== state.shownProgram) showProgramText(program);
  if (state.result) playback.jumpToLine(line, program);
  programView.setCurrent(line); // exact line even if it has no motion
}

// ---- Frame ----

function showFrame({ time, total, playing, motion }) {
  $("play").textContent = playing ? "Pause" : "Play";
  if (!state.path || !state.result) return;
  const s = stateAt(state.path, time);
  const m = motion >= 0 ? state.result.motions[motion] : null;
  if (renderer) {
    renderer.setProgress({
      segments: s.segments,
      partial: s.partial,
      tool: s.tool,
      toolDiameter: m ? state.toolDiameters.get(m[2]) : 0,
    });
  }
  if (m) {
    const prog = m[16] ?? 0;
    if (prog !== state.shownProgram) showProgramText(prog);
    programView.setCurrent(m[1], true);
  }
  const fmt = (v) => (Number.isFinite(v) ? v.toFixed(3) : "—");
  $("readout").textContent = m
    ? `${(m[16] ?? 0) ? programName(m[16]) + " " : ""}line ${m[1]} · ${kMotionName[m[0]]}${m[15] ? " (cycle)" : ""} · T${m[2]} · F ${m[3] || "rapid"} · ` +
      `X ${fmt(s.tool && s.tool[0])} Y ${fmt(s.tool && s.tool[1])} Z ${fmt(s.tool && s.tool[2])} · ` +
      `motion ${motion + 1}/${state.result.motions.length} · ${time.toFixed(1)}/${total.toFixed(1)} s (display pacing)`
    : "";
}

// ---- Controls ----

$("play").addEventListener("click", () => playback.toggle());
$("step").addEventListener("click", () => playback.stepForward());
$("back").addEventListener("click", () => playback.stepBack());
$("rewind").addEventListener("click", () => playback.reset());
$("next-issue").addEventListener("click", () => {
  if (!state.result) return;
  // Next main-program issue after the current line (issues inside subprograms are reached from the
  // list or the program selector).
  const cur = state.result.motions[Math.max(0, stateAt(state.path, playback.time).motion)];
  const curLine = cur && (cur[16] ?? 0) === 0 ? cur[1] : 0;
  const main = (state.result.issues || []).filter((i) => i.line > 0 && !i.program);
  const next = main.find((i) => i.line > curLine) || main[0];
  if (next) jumpToLine(next.line, 0);
});
$("speed").addEventListener("change", (e) => {
  const v = e.target.value;
  playback.setSpeed(v === "max" ? "max" : Number(v));
});
document.addEventListener("keydown", (e) => {
  if (e.target.tagName === "INPUT" || e.target.tagName === "SELECT") return;
  if (e.key === " ") { e.preventDefault(); playback.toggle(); }
  else if (e.key === "ArrowRight") playback.stepForward();
  else if (e.key === "ArrowLeft") playback.stepBack();
});
