// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
//
// hsim web app: wires the file inputs, the engine worker, the program view, playback, the issue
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
const kStatuses = new Set(["verified", "issues found", "cannot verify"]);
const kSeverityLabel = { error: "Error", cannot_verify: "Cannot verify", warning: "Warning" };
const kMotionName = ["rapid", "feed", "arc", "home"];

const state = {
  programText: null,
  programName: "",
  setupText: null,
  setupName: "",
  toolDiameters: new Map(),
  result: null,
  path: null,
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
    motions: [],
    issues: [{ kind: "engine", severity: "cannot_verify", line: 0, message }],
    assumptions: [],
  };
}

// ---- Inputs ----

async function readFile(file) {
  return await file.text();
}

function setProgram(text, name) {
  state.programText = text;
  state.programName = name;
  $("program-name").textContent = name;
  programView.setText(text);
  run();
}

function setSetup(text, name) {
  state.setupText = text;
  state.setupName = name;
  $("setup-name").textContent = name;
  state.toolDiameters = new Map();
  try {
    // Display only (tool size in the viewer); the engine validates the setup itself.
    for (const t of JSON.parse(text).tools || []) state.toolDiameters.set(t.number, t.diameter);
  } catch {
    /* the engine reports the error */
  }
  run();
}

$("open-program").addEventListener("change", async (e) => {
  const f = e.target.files[0];
  if (f) setProgram(await readFile(f), f.name);
  e.target.value = "";
});
$("open-setup").addEventListener("change", async (e) => {
  const f = e.target.files[0];
  if (f) setSetup(await readFile(f), f.name);
  e.target.value = "";
});
$("example").addEventListener("change", (e) => {
  const name = e.target.value;
  e.target.value = "";
  if (name) loadExample(name);
});

async function loadExample(name) {
  try {
    const [prog, setup] = await Promise.all([
      fetch(`examples/${name}.nc`).then((r) => r.text()),
      fetch(`examples/${name}.setup.json`).then((r) => r.text()),
    ]);
    state.programText = null; // avoid a run with a mismatched setup
    setSetup(setup, `${name}.setup.json (example)`);
    setProgram(prog, `${name}.nc (example)`);
  } catch (err) {
    showResult(failure("could not load example: " + err));
  }
}

// ?example=haas_simple_contour opens a bundled example (handy for a quick check of a new install).
const exampleParam = new URLSearchParams(location.search).get("example");
if (exampleParam && /^[a-z0-9_]+$/.test(exampleParam)) loadExample(exampleParam);

document.addEventListener("dragover", (e) => e.preventDefault());
document.addEventListener("drop", async (e) => {
  e.preventDefault();
  for (const f of e.dataTransfer.files) {
    if (/\.json$/i.test(f.name)) setSetup(await readFile(f), f.name);
    else setProgram(await readFile(f), f.name);
  }
});

// ---- Run ----

function run() {
  if (state.programText == null) return;
  if (state.setupText == null) {
    showResult(failure("open a job setup (.json) to check this program"));
    return;
  }
  state.runId += 1;
  setBanner("running", "Checking…", "");
  worker.postMessage({ id: state.runId, program: state.programText, setup: state.setupText });
}

// ---- Results ----

function setBanner(cls, title, detail) {
  const b = $("banner");
  b.className = "banner banner-" + cls;
  $("banner-title").textContent = title;
  $("banner-detail").textContent = detail;
}

function issuePosition(result, line) {
  for (const m of result.motions) {
    if (m[1] !== line) continue;
    if ([m[7], m[8], m[9]].every(Number.isFinite)) return [m[7], m[8], m[9]];
    if ([m[4], m[5], m[6]].every(Number.isFinite)) return [m[4], m[5], m[6]];
  }
  return null;
}

async function showResult(result) {
  state.result = result;
  const cls = result.status === "verified" ? "verified" : result.status === "issues found" ? "issues" : "cannot";
  const title = result.status === "verified" ? "Verified" : result.status === "issues found" ? "Issues found" : "Cannot verify";
  setBanner(cls, title, result.summary || "");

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
      head.textContent = `${kSeverityLabel[i.severity] || i.severity} · ${i.line > 0 ? "line " + i.line : "program"} · ${i.kind}`;
      const msg = document.createElement("div");
      msg.textContent = i.message;
      li.append(head, msg);
      if (i.wcs) {
        const off = document.createElement("div");
        off.className = "issue-offset";
        off.textContent = `${i.wcs} offset used: ${(i.workOffset || []).join(", ")}`;
        li.append(off);
      }
      if (i.line > 0) li.addEventListener("click", () => jumpToLine(i.line));
      return li;
    }),
  );
  programView.setMarks(issues);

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
        .map((i) => ({ position: issuePosition(result, i.line), severity: i.severity }))
        .filter((m) => m.position),
    );
    renderer.frameAll();
  }
  playback.load(result, state.path);
  // Show the whole backplot after a run; press Play to watch it cut from the start.
  playback.seekEnd();
}

function jumpToLine(line) {
  if (!state.result) {
    programView.setCurrent(line);
    return;
  }
  playback.jumpToLine(line);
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
  if (m) programView.setCurrent(m[1], true);
  const fmt = (v) => (Number.isFinite(v) ? v.toFixed(3) : "—");
  $("readout").textContent = m
    ? `N line ${m[1]} · ${kMotionName[m[0]]}${m[15] ? " (cycle)" : ""} · T${m[2]} · F ${m[3] || "rapid"} · ` +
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
  const cur = state.result.motions[Math.max(0, stateAt(state.path, playback.time).motion)];
  const curLine = cur ? cur[1] : 0;
  const next = (state.result.issues || []).find((i) => i.line > curLine) || (state.result.issues || []).find((i) => i.line > 0);
  if (next) jumpToLine(next.line);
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
