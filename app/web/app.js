// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
//
// hsim web app: wires the file inputs (machine file, job file, program, subprograms), the engine
// worker, the program view, playback, the issue list, and the machine view. Everything runs
// locally; files are read with the File API and never uploaded.
//
// Fail closed in the UI too: the banner says "Verified" only when the engine returned exactly
// "verified" in a result the app could fully decode. A worker failure, an unreadable result, a
// blob that does not match its table, or an unknown status shows "cannot verify".
import { createTimeline, jointMap, linkOffsets, sampleTimeline, TimelineKind } from "./machine_model.js";
import { buildPath, stateAt } from "./path_model.js";
import { createPlayback } from "./playback.js";
import { createProgramView } from "./program_view.js";
import { loadRenderer } from "./renderer.js";
import { arrayOf, decodeResult, failureResult, headerProblem, meshOf } from "./result_model.js";

const $ = (id) => document.getElementById(id);
const kSeverityLabel = { error: "Error", cannot_verify: "Cannot verify", warning: "Warning" };
const kMotionName = ["rapid", "feed", "arc", "G28 home"];
const kSegmentName = { 4: "M06: Z to tool change", 5: "M06: tool change" };
const kStageLabel = { input: "files", prerun: "pre-run", simulation: "simulation" };
const kKindLabel = {
  fixture_contact: "fixture contact",
  machine_contact: "machine contact",
  holder_contact: "holder contact",
  shank_contact: "shank contact",
  spindle_contact: "spindle contact",
  rapid_into_stock: "rapid into stock",
  near_miss: "near miss",
  axis_overtravel: "axis over travel",
  feed_over_limit: "feed over limit",
  spindle_off_feed: "feed with spindle off",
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
  stockTimes: [],
  toolDiameters: new Map(),
  selectedIssue: -1,
  shownProgram: 0, // index into header.programs; 0 = main program
  runId: 0,
  scrubbing: false,
};

const programView = createProgramView($("program"), { onLineClick: (line) => jumpToLine(line) });
let renderer = null;
const playback = createPlayback({ onFrame: showFrame });

const worker = new Worker(new URL("./worker.js", import.meta.url), { type: "module" });
worker.onmessage = (e) => {
  const { id, ok, header, data, error } = e.data;
  if (id !== state.runId) return; // superseded
  if (!ok) return showResult(failureResult("engine failed: " + error));
  const problem = headerProblem(header);
  if (problem) return showResult(failureResult(problem));
  let decoded;
  try {
    decoded = decodeResult(header, data);
  } catch (err) {
    return showResult(failureResult("engine result could not be decoded: " + err.message));
  }
  showResult(decoded);
};
worker.onerror = (e) => {
  e.preventDefault();
  showResult(failureResult("engine could not start: " + (e.message || "worker error")));
};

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
  // The shop's machine file is a placeholder: every run must say "cannot verify". The job is the
  // test machine's, so a machine mismatch is reported as well.
  placeholder: { machine: "shop_haas_vmc.machine.json", job: "vise_basic.job.json", program: "haas_simple_contour.nc" },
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
    const [machine, job, program] = await Promise.all([get(ex.machine), get(ex.job), get(ex.program)]);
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
  setBanner("running", "Checking…", "simulating the program on the machine model");
  worker.postMessage({
    id: state.runId,
    machine: state.machine.text,
    job: state.job.text,
    program: state.program.text,
    subprograms: state.subprograms.map((f) => ({ name: f.name, text: f.text })),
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

function issueWhere(i) {
  if (i.line > 0) return (i.program ? i.program + " " : "") + "line " + i.line;
  return i.program ? i.program : i.stage === "prerun" || i.stage === "input" ? "setup" : "program";
}

const fmt = (v, d = 3) => (Number.isFinite(v) ? v.toFixed(d) : "—");

function textEl(tag, cls, text) {
  const e = document.createElement(tag);
  if (cls) e.className = cls;
  e.textContent = text;
  return e;
}

function showSetup(h) {
  const s = h.setup;
  $("setup-info").textContent = s
    ? `Machine: ${s.machineName} (${s.machineId}) · setup ${s.setupWcs} = ${(s.workOffset || []).join(", ")} · ` +
      `${(s.fixtures || []).length} fixture(s) checked for contact`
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
  // Tool and offset sanity (display): the H register the tool uses next to its real gauge length.
  // The simulation hangs the real tool by its gauge length, so a wrong H shows up as contacts.
  const box = $("tool-info");
  box.replaceChildren();
  const tools = h.tools || [];
  const lengths = (s && s.lengthOffsets) || {};
  const used = new Set();
  const tl = arrayOf(state.result, "motion/tool", Int32Array);
  for (let i = 0; i < tl.length; ++i) used.add(tl[i]);
  for (const t of tools) {
    if (!used.has(t.number)) continue;
    const hv = lengths[String(t.lengthOffset)];
    const diff = Number.isFinite(hv) ? hv - t.gaugeLength : NaN;
    const row = textEl(
      "div",
      Math.abs(diff) > 0.01 ? "tool-row tool-mismatch" : "tool-row",
      `T${t.number} ${t.description || ""} · Ø${fmt(t.diameter, 2)} · H${t.lengthOffset} = ${fmt(hv, 3)} · gauge ${fmt(t.gaugeLength, 3)}` +
        (Math.abs(diff) > 0.01 ? ` · H differs from the gauge length by ${fmt(diff, 3)} mm` : ""),
    );
    box.append(row);
  }
}

function showList(id, items) {
  $(id).replaceChildren(...items.map((a) => textEl("li", "", a)));
}

async function showResult(result) {
  state.result = result;
  state.selectedIssue = -1;
  const h = result.header;
  // Only the exact engine status "verified" is shown as verified.
  const cls = h.status === "verified" ? "verified" : h.status === "issues found" ? "issues" : "cannot";
  const title = h.status === "verified" ? "Verified" : h.status === "issues found" ? "Problems found" : "Cannot verify";
  const firstCv = h.issues.find((i) => i.severity === "cannot_verify" && i.line > 0);
  const detail = (h.summary || "") + (cls === "cannot" && firstCv ? ` · first at ${issueWhere(firstCv)}` : "");
  setBanner(cls, title, detail);
  showSetup(h);
  showList("assumptions", h.assumptions || []);
  showList("display-notes", h.displayNotes || []);
  $("display-notes-box").hidden = !(h.displayNotes || []).length;

  const issues = h.issues;
  const counts = { error: 0, warning: 0, cannot_verify: 0 };
  for (const i of issues) counts[i.severity] = (counts[i.severity] || 0) + 1;
  $("issue-count").textContent = String(issues.length);
  $("issue-breakdown").textContent = issues.length
    ? `${counts.error} error · ${counts.warning} warning · ${counts.cannot_verify} cannot verify`
    : "";
  $("issues").replaceChildren(
    ...issues.map((i, k) => {
      const li = document.createElement("li");
      li.className = "issue issue-" + i.severity + (i.kind === "near_miss" ? " issue-near" : "");
      li.dataset.index = String(k);
      li.append(
        textEl(
          "div",
          "issue-head",
          `${kSeverityLabel[i.severity] || i.severity} · ${kKindLabel[i.kind] || i.kind} · ${issueWhere(i)} · ${kStageLabel[i.stage] || i.stage || ""}`,
        ),
        textEl("div", "", i.message),
      );
      const facts = [];
      if (i.bodies && i.bodies.length) facts.push("bodies: " + i.bodies.join(" / "));
      if (i.axes && Object.keys(i.axes).length)
        facts.push("machine " + Object.entries(i.axes).map(([a, v]) => `${a}${fmt(v)}`).join(" "));
      if (i.workOffset) facts.push(`${i.workOffset} ${(i.workOffsetValue || []).map((v) => fmt(v)).join(", ")}`);
      if (i.tool) facts.push(`T${i.tool}` + (i.lengthOffset >= 0 ? ` H${i.lengthOffset}=${fmt(i.lengthOffsetValue)}` : " no H"));
      if (i.kind === "near_miss" && Number.isFinite(i.distance)) facts.push(`clearance ${fmt(i.distance)} mm`);
      if (facts.length) li.append(textEl("div", "issue-offset", facts.join(" · ")));
      li.addEventListener("click", () => selectIssue(k));
      return li;
    }),
  );
  updateProgramSelect(h.programs || [""]);
  showProgramText(0);

  state.path = buildPath(result);
  state.timeline = createTimeline(result);
  state.stockTimes = (h.stockSnapshots || []).map((s) => (Number.isFinite(s.time) ? s.time : 0));
  state.toolDiameters = new Map((h.tools || []).map((t) => [t.number, t.diameter]));
  if (!renderer) {
    try {
      renderer = await loadRenderer($("viewport"));
      applyToggles();
    } catch (err) {
      $("viewport").textContent = "3D view unavailable: " + err;
    }
  }
  if (renderer) {
    renderer.setScene({ stock: h.stock || null, path: state.path, machine: machineScene(result) });
    showMarkers();
    renderer.setHighlight([]);
  }
  playback.load(result, state.path);
  // Show the whole run after a check, or the first problem; press Play to watch from the start.
  const firstProblem = issues.findIndex((i) => i.severity !== "warning" && Number.isFinite(i.time));
  if (firstProblem >= 0) selectIssue(firstProblem);
  else playback.seekEnd();
  if (renderer) renderer.frameAll();
}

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
    list.push({ position: i.position, severity: i.severity, nearMiss: i.kind === "near_miss", selected: k === state.selectedIssue });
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
  $("clock").textContent = `${time.toFixed(1)} / ${total.toFixed(1)} s`;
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
      `F ${feed > 0 ? feed.toFixed(0) : "rapid"}`,
      `S ${rpm > 0 && flags & 8 ? rpm.toFixed(0) : "off"}`,
    );
  }
  const w = s.toolWcs;
  if (w) parts.push(`work X${fmt(w[0])} Y${fmt(w[1])} Z${fmt(w[2])}`);
  if (h.machine && h.machine.drawn) {
    const j = sample.joints;
    parts.push(`machine X${fmt(j[0])} Y${fmt(j[1])} Z${fmt(j[2])}`);
  }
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

document.addEventListener("keydown", (e) => {
  if (e.target.tagName === "INPUT" || e.target.tagName === "SELECT" || $("about").open) return;
  if (e.key === " ") { e.preventDefault(); playback.toggle(); }
  else if (e.key === "ArrowRight") playback.stepForward();
  else if (e.key === "ArrowLeft") playback.stepBack();
  else if (e.key === "Home") playback.reset();
  else if (e.key === "n" || e.key === "N") stepIssue(1);
  else if (e.key === "p" || e.key === "P") stepIssue(-1);
});
