// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
//
// Offset pages model: the job file's `length_offsets`, `diameter_offsets`, `work_offsets` and
// `g52_at_start` (hsim.job/4 and /3, docs/formats/hsim-setup.md) as the Haas control's TOOL OFFSET page
// (one row per tool number 1..tool_capacity: H geometry, H wear, D geometry, D wear) and WORK
// ZERO OFFSET page (G52, G54..G59: X, Y, Z), for typing them in from photos of the control.
// Pure functions, no DOM: used by offset_page_view.js and the Node.js tests
// (tools/wasm/hsim_wasm_test.js).
//
// Rules (fail closed):
//   - Values are typed in the job file's units, as the control shows them (inch: at most 4
//     decimals; mm: at most 3). The file is written in its own units; nothing is converted.
//   - A blank cell is NOT zero. A row (H pair, D pair, work offset X/Y/Z, G52 X/Y/Z) is written
//     only when every cell of it is filled; a row with some cells blank is an error on the first
//     blank cell. A fully blank row is left out of the file (G52 blank = "unset"), except a row
//     whose value is a placeholder: that one keeps the file's value and its placeholder.
//   - A cell whose value is a placeholder starts blank (the file's guess is shown as a grey hint):
//     typing the value off the control is what the placeholder asks for, so a filled row removes
//     the placeholder entries for that row ("length_offsets.2", "length_offsets.2.wear",
//     "work_offsets.G54", ...). Coarser entries ("length_offsets" as a whole) and every other
//     placeholder stay.
//   - A cell that does not parse is an error on that cell; nothing is written then.
//   - A cell whose text was not changed keeps the file's value exactly. Loading a file and writing
//     it unchanged returns the loaded text byte for byte.
//   - Output is deterministic: registers in numeric order, work offsets G54..G59 then the file's
//     other codes ("G154 P1", ...) in their order, written with setup_editor.js's formatJson.
//   - The row checks (offsetChecks) are hints, not rules: the engine's pre-run checks decide. They
//     repeat the length rule of the engine's setup panel (app/core_api/web/hsim_api.cc,
//     writeSetupPanel: H register = the tool's length_offset, or its number when 0; L = H total -
//     S) so that a wrong row shows while typing.

import { formatJson } from "./setup_editor.js";

export const kWorkCodes = ["G54", "G55", "G56", "G57", "G58", "G59"];
export const kToolColumns = [
  { part: "length_offsets", comp: "geometry", label: "H geometry" },
  { part: "length_offsets", comp: "wear", label: "H wear" },
  { part: "diameter_offsets", comp: "geometry", label: "D geometry" },
  { part: "diameter_offsets", comp: "wear", label: "D wear" },
];
const kAxes = ["X", "Y", "Z"];

// ---- Numbers ----

const kPlain = /^[+-]?(\d+\.?\d*|\.\d+)$/;

// Text as the control writes it ("-15.", "-.5", "1.0000") -> number, or {error}.
function parseCell(text, digits) {
  const t = String(text).trim();
  if (!kPlain.test(t)) return { error: `"${text}" is not a number` };
  const dot = t.indexOf(".");
  if (dot >= 0 && t.length - dot - 1 > digits) return { error: `"${text}" has more than ${digits} decimals (the control shows ${digits})` };
  const v = Number(t);
  return Number.isFinite(v) ? { value: v === 0 ? 0 : v } : { error: `"${text}" is not a number` };
}

function valueText(v, digits) {
  if (typeof v !== "number" || !Number.isFinite(v)) return "";
  const t = v.toFixed(digits);
  return /^-0\.?0*$/.test(t) ? t.slice(1) : t;
}

const isBlank = (text) => String(text).trim() === "";

// ---- Page ----

// Builds the page from the job file text and (optionally) the machine file text (rows:
// tool_capacity; D column label: controller_settings.d_offset_measure, controller_profile in version 3). Returns
// {error, text, doc, units, digits, capacity, dMeasure, rows, work, g52, otherWork, groups}.
// `rows`: [{num, groups: {length_offsets, diameter_offsets}}]; `work`: [{code, group}];
// `g52`: group. A group: {field, cells: [{id, text, initialText, hint}], placeholder (a
// placeholder covers it), original (the file's value, or undefined)}.
export function createOffsetPage(jobText, machineText) {
  const page = { error: "", text: jobText, doc: null, units: "mm", digits: 3, capacity: 20, dMeasure: "diameter",
    rows: [], work: [], g52: null, otherWork: [], groups: new Map(), machineNote: "" };
  let doc;
  try {
    doc = JSON.parse(jobText);
  } catch (e) {
    page.error = `job file is not JSON: ${e.message}`;
    return page;
  }
  if (!doc || typeof doc !== "object" || Array.isArray(doc)) {
    page.error = "job file is not a JSON object";
    return page;
  }
  page.doc = doc;
  page.units = doc.units === "inch" ? "inch" : "mm";
  page.digits = page.units === "inch" ? 4 : 3;
  let machine = null;
  if (machineText) {
    try {
      machine = JSON.parse(machineText);
    } catch {
      machine = null;
    }
  }
  if (machine && Number.isInteger(machine.tool_capacity) && machine.tool_capacity > 0) {
    page.capacity = machine.tool_capacity;
  } else {
    page.machineNote = "No readable machine file: showing 20 tool rows.";
  }
  const settings = machine && (machine.controller_settings || machine.controller_profile);   // version 4 or 3
  const dm = settings && settings.d_offset_measure;
  page.dMeasure = dm === "radius" ? "radius" : "diameter";

  const placeholders = Array.isArray(doc.placeholders) ? doc.placeholders.filter((p) => p && typeof p.field === "string").map((p) => p.field) : [];
  const covered = (field) => placeholders.some((p) => p === field || p.startsWith(field + ".") || p.startsWith(field + "[") ||
    field.startsWith(p + ".") || field.startsWith(p + "["));

  const makeGroup = (field, ids, original, values) => {
    const placeholder = covered(field);
    const cells = ids.map((id, k) => {
      const t = valueText(values ? values[k] : undefined, page.digits);
      return { id, text: placeholder ? "" : t, initialText: placeholder ? "" : t, hint: placeholder ? t : "" };
    });
    const g = { field, cells, placeholder, original };
    page.groups.set(field, g);
    return g;
  };

  // Tool rows: 1..capacity, and any register of the file beyond it.
  const regs = (part) => (doc[part] && typeof doc[part] === "object" && !Array.isArray(doc[part]) ? doc[part] : {});
  let last = page.capacity;
  for (const part of ["length_offsets", "diameter_offsets"]) {
    for (const k of Object.keys(regs(part))) if (/^[1-9]\d*$/.test(k)) last = Math.max(last, Number(k));
  }
  for (let n = 1; n <= last; ++n) {
    const row = { num: n, groups: {} };
    for (const part of ["length_offsets", "diameter_offsets"]) {
      const o = regs(part)[String(n)];
      const ok = o && typeof o === "object";
      row.groups[part] = makeGroup(`${part}.${n}`, [`${part}.${n}.geometry`, `${part}.${n}.wear`], ok ? o : undefined,
        ok ? [o.geometry, o.wear] : null);
    }
    page.rows.push(row);
  }

  // Work offsets.
  const wo = doc.work_offsets && typeof doc.work_offsets === "object" && !Array.isArray(doc.work_offsets) ? doc.work_offsets : {};
  for (const code of kWorkCodes) {
    const v = Array.isArray(wo[code]) ? wo[code] : undefined;
    page.work.push({ code, group: makeGroup(`work_offsets.${code}`, [0, 1, 2].map((i) => `work_offsets.${code}[${i}]`), v, v) });
  }
  page.otherWork = Object.keys(wo).filter((c) => !kWorkCodes.includes(c));
  const g52 = Array.isArray(doc.g52_at_start) ? doc.g52_at_start : undefined;
  page.g52 = makeGroup("g52_at_start", [0, 1, 2].map((i) => `g52_at_start[${i}]`), doc.g52_at_start, g52);
  return page;
}

function findCell(page, cellId) {
  for (const g of page.groups.values()) {
    const c = g.cells.find((x) => x.id === cellId);
    if (c) return { group: g, cell: c };
  }
  return null;
}

export function cellText(page, cellId) {
  const f = findCell(page, cellId);
  return f ? f.cell.text : undefined;
}

export function setCell(page, cellId, text) {
  const f = findCell(page, cellId);
  if (!f) throw new Error(`offset page: no cell ${cellId}`);
  f.cell.text = String(text);
}

// Cell ids in page order: the tool table row by row, then G52, G54..G59.
export function cellOrder(page) {
  const ids = [];
  for (const r of page.rows) for (const c of kToolColumns) ids.push(`${c.part}.${r.num}.${c.comp}`);
  for (const c of page.g52.cells) ids.push(c.id);
  for (const w of page.work) for (const c of w.group.cells) ids.push(c.id);
  return ids;
}

// The error of one cell as it stands ("" when it parses or is blank).
export function cellProblem(page, cellId) {
  const f = findCell(page, cellId);
  if (!f || isBlank(f.cell.text)) return "";
  const r = parseCell(f.cell.text, page.digits);
  return r.error || "";
}

// State of a group: "blank" | "partial" | "filled", with its parsed values when filled and valid.
function groupState(page, g) {
  const blank = g.cells.filter((c) => isBlank(c.text));
  if (blank.length === g.cells.length) return { state: "blank" };
  if (blank.length) return { state: "partial", blankCell: blank[0] };
  const values = [];
  const errors = [];
  g.cells.forEach((c, k) => {
    const unchanged = c.text === c.initialText && g.original !== undefined;
    if (unchanged) {
      values.push(Array.isArray(g.original) ? g.original[k] : g.original[k === 0 ? "geometry" : "wear"]);
      return;
    }
    const r = parseCell(c.text, page.digits);
    if (r.error) errors.push({ cell: c.id, message: r.error });
    values.push(r.value);
  });
  return { state: "filled", values, errors };
}

// ---- Writing ----

// Writes the job file. Returns {text, errors: [{cell, field, message}], removed: [placeholder
// fields], filled: [group fields written from typed values]}; `text` is null when there are errors.
export function buildJob(page) {
  if (!page.doc) return { text: null, errors: [{ cell: "", field: "", message: page.error }], removed: [], filled: [] };
  const doc = JSON.parse(JSON.stringify(page.doc));
  const errors = [];
  const filled = [];
  const done = new Set();   // placeholder groups whose row was filled
  // Value of a group to write: undefined = leave out.
  const resolve = (g) => {
    const s = groupState(page, g);
    if (s.state === "blank") return g.placeholder ? g.original : undefined;
    if (s.state === "partial") {
      errors.push({ cell: s.blankCell.id, field: g.field, message: `${g.field}: enter every value of the row (a blank cell is not zero)` });
      return undefined;
    }
    for (const e of s.errors) errors.push({ cell: e.cell, field: g.field, message: `${e.cell}: ${e.message}` });
    if (s.errors.length) return undefined;
    if (g.placeholder) done.add(g.field);
    if (g.cells.some((c) => c.text !== c.initialText)) filled.push(g.field);
    return s.values;
  };

  for (const part of ["length_offsets", "diameter_offsets"]) {
    const old = doc[part] && typeof doc[part] === "object" && !Array.isArray(doc[part]) ? doc[part] : {};
    const out = {};
    for (const r of page.rows) {
      const v = resolve(r.groups[part]);
      if (v === undefined) continue;
      out[String(r.num)] = Array.isArray(v) ? { geometry: v[0], wear: v[1] } : v;
    }
    // Keys that are not tool rows (not canonical register numbers) are kept as they are; the
    // engine's reader says what is wrong with them.
    for (const k of Object.keys(old)) if (!/^[1-9]\d*$/.test(k)) out[k] = old[k];
    if (part in doc || Object.keys(out).length) doc[part] = out;
  }
  {
    const old = doc.work_offsets && typeof doc.work_offsets === "object" && !Array.isArray(doc.work_offsets) ? doc.work_offsets : {};
    const out = {};
    for (const w of page.work) {
      const v = resolve(w.group);
      if (v !== undefined) out[w.code] = v;
    }
    for (const c of page.otherWork) out[c] = old[c];
    if ("work_offsets" in doc || Object.keys(out).length) doc.work_offsets = out;
  }
  {
    const v = resolve(page.g52);
    if (v !== undefined) doc.g52_at_start = v;
    else if ("g52_at_start" in doc) doc.g52_at_start = "unset";
  }

  // Placeholders of the filled rows leave the list (the row field itself or a field inside it).
  const removed = [];
  if (Array.isArray(doc.placeholders)) {
    doc.placeholders = doc.placeholders.filter((p) => {
      if (!p || typeof p.field !== "string") return true;
      for (const f of done) {
        if (p.field === f || p.field.startsWith(f + ".") || p.field.startsWith(f + "[")) {
          removed.push(p.field);
          return false;
        }
      }
      return true;
    });
  }
  if (errors.length) return { text: null, errors, removed: [], filled };
  const same = JSON.stringify(doc) === JSON.stringify(page.doc);
  return { text: same ? page.text : formatJson(doc), errors, removed, filled };
}

// ---- Paste ----

// Pasted lines, one row each, separated by tabs, spaces, commas or semicolons:
//   "<tool number> <H geometry> <H wear> <D geometry> <D wear>"  (trailing values may be left off)
//   "G54 <X> <Y> <Z>" (also G52, G55..G59)
// Fills the cells as text (a bad number shows as that cell's error). Returns {rows: [labels
// filled], errors: [{line, message}]}.
export function pasteRows(page, text) {
  const rows = [];
  const errors = [];
  String(text).split(/\r?\n/).forEach((line, i) => {
    const tokens = line.trim().split(/[\s,;]+/).filter((t) => t);
    if (!tokens.length) return;
    const head = tokens[0].toUpperCase();
    if (/^G5[2-9]$/.test(head)) {
      const g = head === "G52" ? page.g52 : page.work.find((w) => w.code === head).group;
      if (tokens.length !== 4) {
        errors.push({ line: i + 1, message: `line ${i + 1}: ${head} needs X, Y and Z` });
        return;
      }
      g.cells.forEach((c, k) => { c.text = tokens[k + 1]; });
      rows.push(head);
      return;
    }
    if (!/^\d+$/.test(head)) {
      errors.push({ line: i + 1, message: `line ${i + 1}: starts with "${tokens[0]}", not a tool number or G52..G59` });
      return;
    }
    const row = page.rows.find((r) => r.num === Number(head));
    if (!row) {
      errors.push({ line: i + 1, message: `line ${i + 1}: no tool row ${head} (1..${page.rows.length})` });
      return;
    }
    if (tokens.length < 2 || tokens.length > 5) {
      errors.push({ line: i + 1, message: `line ${i + 1}: expected the tool number and 1 to 4 values, got ${tokens.length - 1}` });
      return;
    }
    tokens.slice(1).forEach((t, k) => {
      const col = kToolColumns[k];
      setCell(page, `${col.part}.${row.num}.${col.comp}`, t);
    });
    rows.push(String(row.num));
  });
  return { rows, errors };
}

// A paste into one cell. Several values (a block copied from a spreadsheet or a text file):
// lines that all start with a tool number or G52..G59 are rows (pasteRows); otherwise the block
// fills the tool table from this cell rightwards and downwards. One value: not handled (the
// browser pastes it). Returns {handled, rows, errors}.
export function pasteAt(page, cellId, text) {
  const lines = String(text).split(/\r?\n/).map((l) => l.trim()).filter((l) => l);
  const tokens = lines.map((l) => l.split(/[\s,;]+/).filter((t) => t));
  if (tokens.length === 0 || (tokens.length === 1 && tokens[0].length === 1)) return { handled: false, rows: [], errors: [] };
  const numbered = tokens.every((t) => t.length >= 2 && (/^\d+$/.test(t[0]) || /^G5[2-9]$/i.test(t[0])));
  if (numbered) return { handled: true, ...pasteRows(page, text) };
  const m = /^(length_offsets|diameter_offsets)\.(\d+)\.(geometry|wear)$/.exec(cellId);
  if (!m) return { handled: true, rows: [], errors: [{ line: 0, message: "paste a block of several values into the tool table, or rows that start with G52..G59" }] };
  const startCol = kToolColumns.findIndex((c) => c.part === m[1] && c.comp === m[3]);
  const startRow = page.rows.findIndex((r) => r.num === Number(m[2]));
  const rows = [];
  const errors = [];
  tokens.forEach((t, i) => {
    const row = page.rows[startRow + i];
    if (!row) {
      errors.push({ line: i + 1, message: `line ${i + 1}: past the last tool row` });
      return;
    }
    if (startCol + t.length > kToolColumns.length) {
      errors.push({ line: i + 1, message: `line ${i + 1}: ${t.length} values do not fit right of this cell` });
      return;
    }
    t.forEach((v, k) => {
      const col = kToolColumns[startCol + k];
      setCell(page, `${col.part}.${row.num}.${col.comp}`, v);
    });
    rows.push(String(row.num));
  });
  return { handled: true, rows, errors };
}

// ---- Row checks (hints) ----

// Total of an H or D group as it will be written: {total, guess} (guess: a placeholder kept
// blank, so the file's value is used), or null when the row is left out or does not parse.
function groupTotal(page, g) {
  const s = groupState(page, g);
  if (s.state === "blank") {
    if (g.placeholder && g.original && typeof g.original === "object" && !Array.isArray(g.original) &&
        typeof g.original.geometry === "number" && typeof g.original.wear === "number") {
      return { total: g.original.geometry + g.original.wear, guess: true };
    }
    return null;
  }
  if (s.state !== "filled" || s.errors.length || s.values.some((v) => typeof v !== "number")) return null;
  return { total: s.values[0] + s.values[1], guess: false };
}

// How the job measured H: {kind, s (S in file units, or null), referenceTool, label}.
export function lengthReference(doc) {
  const r = doc && doc.tool_length_reference;
  const kind = r && typeof r.kind === "string" ? r.kind : "";
  if (kind === "reference_tool") {
    const s = typeof r.gauge_length === "number" ? -r.gauge_length : null;
    return { kind, s, referenceTool: Number.isInteger(r.tool) ? r.tool : null, label: `L = H + reference tool T${r.tool} length` };
  }
  if (kind === "table_setter") return { kind, s: typeof r.setter_top_z === "number" ? r.setter_top_z : null, referenceTool: null, label: "L = H - setter top Z" };
  if (kind === "tool_length") return { kind, s: 0, referenceTool: null, label: "L = H" };
  return { kind, s: null, referenceTool: null, label: "L unknown (no tool_length_reference)" };
}

// Job tools as the engine's setup panel sees them: [{number, h, d, gaugeLength, description}].
export function jobTools(doc) {
  const list = doc && doc.tool_library && Array.isArray(doc.tool_library.tools) ? doc.tool_library.tools : [];
  return list.filter((t) => t && Number.isInteger(t.number)).map((t) => ({
    number: t.number,
    h: Number.isInteger(t.length_offset) && t.length_offset > 0 ? t.length_offset : t.number,
    d: Number.isInteger(t.diameter_offset) && t.diameter_offset > 0 ? t.diameter_offset : t.number,
    gaugeLength: typeof t.gauge_length === "number" ? t.gauge_length : null,
    description: typeof t.description === "string" ? t.description : "",
  }));
}

// Hints per tool row, from the values as typed. Returns {reference, tolerance, notes: [text],
// rows: {num: {length (L, file units, or null), guess, messages: [{level: "warn"|"info"|"ok",
// text}]}}}. Warnings do not block writing.
export function offsetChecks(page) {
  const out = { reference: null, tolerance: null, notes: [], rows: {} };
  if (!page.doc) return out;
  const doc = page.doc;
  const ref = lengthReference(doc);
  out.reference = ref;
  const tol = typeof doc.length_check_tolerance === "number" ? doc.length_check_tolerance : null;
  out.tolerance = tol;
  const u = page.units === "inch" ? "in" : "mm";
  const fmt = (v) => `${valueText(v, page.digits)} ${u}`;
  const ph = Array.isArray(doc.placeholders) ? doc.placeholders.map((p) => p && p.field) : [];
  if (ref.kind === "reference_tool" && ph.includes("tool_length_reference.gauge_length")) {
    out.notes.push("The reference tool length (tool_length_reference.gauge_length) is still a placeholder: L uses the file's guess.");
  }
  if (ph.includes("length_check_tolerance")) out.notes.push("length_check_tolerance is still a placeholder.");
  const tools = jobTools(doc);
  for (const r of page.rows) {
    const h = groupTotal(page, r.groups.length_offsets);
    const msgs = [];
    const length = h && ref.s !== null ? h.total - ref.s : null;
    if (h && h.guess) msgs.push({ level: "warn", text: `H${r.num} is a placeholder: the file keeps its guess (${fmt(h.total)}) until you type the value` });
    const isRef = ref.kind === "reference_tool" && ref.referenceTool === r.num;
    if (isRef) {
      if (!h) msgs.push({ level: "warn", text: `H${r.num} is the reference tool's register: enter it (should read 0)` });
      else if (tol !== null && Math.abs(h.total) > tol) msgs.push({ level: "warn", text: `reference tool T${r.num}: H should read 0, is ${fmt(h.total)}` });
      else msgs.push({ level: "ok", text: `reference tool T${r.num}: H = 0` });
    }
    const users = tools.filter((t) => t.h === r.num);
    for (const t of users) {
      if (!h) {
        msgs.push({ level: "warn", text: `T${t.number} uses H${r.num}, which is blank` });
        continue;
      }
      if (length === null || t.gaugeLength === null) continue;
      const diff = length - t.gaugeLength;
      const off = tol !== null && Math.abs(diff) > tol;
      msgs.push({ level: off ? "warn" : "ok",
        text: `T${t.number}: L ${fmt(length)} vs gauge length ${fmt(t.gaugeLength)}, ${diff >= 0 ? "+" : ""}${valueText(diff, page.digits)}` +
          (tol !== null ? ` (tolerance ${fmt(tol)})` : "") });
    }
    for (const t of tools.filter((x) => x.d === r.num)) {
      if (!groupTotal(page, r.groups.diameter_offsets)) msgs.push({ level: "info", text: `T${t.number} uses D${r.num}, which is blank (needed for cutter compensation only)` });
    }
    if (!users.length && !isRef && h && h.total !== 0) {
      msgs.push({ level: "info", text: `no job tool uses H${r.num}: counted as a tool left in the carousel` + (length !== null ? ` (L ${fmt(length)})` : "") });
    }
    // A check made on a placeholder's guess proves nothing: never "ok".
    if (h && h.guess) for (const m of msgs) if (m.level === "ok") m.level = "info";
    out.rows[r.num] = { length, guess: !!(h && h.guess), messages: msgs };
  }
  return out;
}
