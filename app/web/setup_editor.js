// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
//
// Setup editor model (task A4): turns the `placeholders` lists of an hsim machine file
// (hsim.machine/4 or /3) and job file (hsim.job/4 or /3) into form fields grouped by the control
// screen the value is read from, applies what the machinist typed, and writes the edited file in
// its own version (a version 3 file becomes version 4 only when the view asks the engine to
// convert it on download: fileVersion, hsim_convert_setup; nothing here converts). Also the rows
// of the printable "data to collect at the machine" checklist. Pure functions, no DOM, no network:
// used by app.js and the Node.js tests (tools/wasm/hsim_wasm_test.js).
//
// Rules (fail closed, docs/formats/hsim-setup.md):
//   - A placeholder entry leaves the file's `placeholders` list ONLY when its "confirmed from the
//     control" box is ticked. Typing a value without confirming writes the value but keeps the
//     entry, so the run still says "cannot verify" for it.
//   - A field whose text was not changed keeps the file's value exactly (no round trip through the
//     displayed digits).
//   - Entry is in the job's units (inch for the shop: 4 decimals, as the Haas shows). A job file
//     is written in its own units; the machine file is always mm, so lengths and feeds typed in
//     inch are converted (x 25.4) when written.
//   - Text that is not a number where a number is needed is an editor error; the file is not
//     written. Whether the values are acceptable is the engine reader's call (hsim_validate_setup):
//     the app runs it on the written file and shows its error with the field path.
//   - Key order of the file is kept (objects are edited in place; JSON.parse keeps insertion order
//     except for integer-like keys such as H registers, which it puts in numeric order).

import { kMmPerInch, unitSystem } from "./units.js";

// ---- Paths ("links[1].joint.min", "work_offsets.G154 P1", "tool_library.tools[0]") ----

export function parsePath(field) {
  const keys = [];
  const re = /([^.[\]]+)|\[(\d+)\]/g;
  let m;
  while ((m = re.exec(field)) !== null) keys.push(m[2] !== undefined ? Number(m[2]) : m[1]);
  return keys;
}

export function pathString(keys) {
  let s = "";
  for (const k of keys) s += typeof k === "number" ? `[${k}]` : s ? `.${k}` : k;
  return s;
}

function getAt(doc, keys) {
  let v = doc;
  for (const k of keys) {
    if (v === null || typeof v !== "object" || !(k in v)) return undefined;
    v = v[k];
  }
  return v;
}

function setAt(doc, keys, value) {
  let v = doc;
  for (let i = 0; i < keys.length - 1; ++i) v = v[keys[i]];
  v[keys[keys.length - 1]] = value;
}

// ---- Control screens ----

// Groups in display order. `test(field)` picks the group of a placeholder entry.
const kJobGroups = [
  { id: "work_offsets", title: "Work offsets (WORK ZERO OFFSET page)", test: (f) => f.startsWith("work_offsets") },
  { id: "g52", title: "G52 shift at program start (WORK ZERO OFFSET page)", test: (f) => f.startsWith("g52_at_start") },
  { id: "tool_offsets", title: "Tool offsets (TOOL OFFSET page: H and D, geometry and wear)", test: (f) => f.startsWith("length_offsets") || f.startsWith("diameter_offsets") },
  { id: "length_reference", title: "Tool length reference (Haimer T1 length) and length check", test: (f) => f.startsWith("tool_length_reference") || f.startsWith("length_check_tolerance") },
  { id: "tools", title: "Tools (measured on the tool: gauge length, stick-out, flutes, diameters, holder)", test: (f) => f.startsWith("tool_library") },
  { id: "boring_bars", title: "Boring bars (measured on the bar)", test: (f) => f.startsWith("boring_bars") },
  { id: "stock_fixtures", title: "Stock and fixtures (boxes in setup work coordinates)", test: (f) => f.startsWith("stock") || f.startsWith("fixtures") },
  { id: "job_other", title: "Other job values", test: () => true },
];
const kBehaviourKeys = ["g28_cancels_length_offset", "g53_ignores_length_offset", "tool_change_xy", "circular_pocket_path"];
// A control setting's field: "controller_settings.<key>" (version 4) or "controller_profile.<key>"
// (version 3, where controller_profile held the setting values).
const isSetting = (f, k) => f === `controller_settings.${k}` || f === `controller_profile.${k}`;
const kMachineGroups = [
  { id: "behaviour", title: "Machine behaviour to test at the control (G28, G53, M06, G12/G13)", test: (f) => kBehaviourKeys.some((k) => isSetting(f, k)) },
  { id: "travels", title: "Travels and rates (jog to the limits; POSITION page in machine coordinates)", test: (f) => f.startsWith("links") },
  { id: "control", title: "Control settings and software version", test: (f) => f.startsWith("controller_profile") || f.startsWith("controller_settings") },
  { id: "rotary", title: "Rotary axes (how the control moves them: ask the maker, or watch a move on the machine)", test: (f) => f.startsWith("rotary") || f === "rapid_path" },
  { id: "identity", title: "Machine model, spindle, tool changer, canned cycles, shop rules", test: (f) => /^(name|max_spindle_rpm|tool_capacity|capabilities|shop_rules|controller|id)\b/.test(f) },
  { id: "tool_changer", title: "Tool changer (umbrella carousel: tape measure, Z at the tool-change position)", test: (f) => f.startsWith("tool_changer") },
  { id: "geometry", title: "Machine geometry (table, spindle nose and head, tool change position)", test: (f) => /^(bodies|spindle|tool_change_position)\b/.test(f) },
  { id: "timing", title: "Cycle time (estimate only)", test: (f) => f.startsWith("timing") },
  { id: "machine_other", title: "Other machine values", test: () => true },
];

// ---- Field kinds ----

// String keys with a fixed set of values (true/false are JSON booleans).
const kEnums = {
  controller: ["fanuc", "haas", "linuxcnc", "grbl", "siemens", "heidenhain"],
  kinematic_type: ["unspecified", "three_axis", "four_axis_table", "table_table", "head_head", "head_table"],
  power_up_units: ["mm", "inch"],
  d_offset_measure: ["unset", "radius", "diameter"],
  comp_startup: ["unset", "type_a", "type_b"],
  comp_style: ["unset", "fanuc", "yasnac"],
  dwell_p_without_decimal: ["unset", "milliseconds", "seconds"],
  g76_g77_shift: ["unset", "x_plus", "x_minus", "y_plus", "y_minus"],
  coordinate_system: ["unset", "persistent_through_reset", "fanuc", "haas", "yasnac"],   // "haas": version 3 only
  g154_selects_work_offset: ["unset", true, false],
  optional_stop: ["unset", "off", "on"],
  g28_cancels_length_offset: ["unset", true, false],
  tool_change_xy: ["unset", "stay", "tool_change_position"],
  circular_pocket_path: ["unset", "semicircle_lead_in"],
  g53_ignores_length_offset: ["unset", true, false],
  // Block delete switch: fixed on (true) or off (false), or "either" (the operator runs it both
  // ways: hsim checks the program in both positions).
  block_delete: [true, false, "either"],
  skip_same_tool_change: ["unset", "off", "on"],
  g72_first_hole: ["unset", "at_start_point", "one_spacing_from_start"],
  h_must_match_t: [true, false],
  // Rotary axes (version 4): rotary.<address>.interpolation / .wrap, rapid_path.
  interpolation: ["unset", "joint_linear"],
  wrap: ["unset", "not_continuous", "unwound", "shortest_path", "signed_direction"],
  rapid_path: ["unset", "synchronized", "independent_axes"],
  kind: ["vise_jaw", "vise_body", "parallel", "clamp", "plate", "table"],
};
// Structural keys: shown, not editable here (changing them changes which other keys exist).
const kFixed = new Set(["type", "shape", "link", "parent", "address", "id", "schema", "units", "do_not_cut", "workpiece_link"]);
const kIntegers = new Set(["number", "length_offset", "diameter_offset", "tool", "tool_capacity", "pockets", "max_subprogram_nesting", "comp_max_non_plane_blocks", "flutes"]);
const kVectorKeys = new Set(["min", "max", "base_center", "gauge_point", "tool_change_position", "axis", "tool_direction", "origin", "g52_at_start", "center_in", "center_parked"]);

// Unit kind of a number at `keys` in a `fileKind` file: "length", "feed", or a fixed label.
function numberUnit(fileKind, keys) {
  const named = keys.filter((k) => typeof k === "string");
  const key = named[named.length - 1] || "";
  if (key.endsWith("_deg") || key.endsWith("_deg_per_min")) return key.endsWith("_per_min") ? "deg/min" : "deg";
  if (named.includes("axis") || named.includes("tool_direction")) return "";   // unit vector
  if (kIntegers.has(key)) return "";
  if (fileKind === "machine") {
    if (named[0] === "timing") return key === "axis_acceleration" ? "mm/s²" : "s";
    if (key === "max_spindle_rpm") return "rpm";
    if (key === "max_feed" || key === "rapid_rate" || key === "positioning_feed") return "feed";
    if (named[0] === "links" && named.includes("joint") && (key === "min" || key === "max")) return "length";
    if (key === "gauge_point" || named[0] === "tool_change_position") return "length";
    if (named[0] === "tool_changer") return "length";   // center_in, center_parked, diameter, underside_z
    if (named[0] === "bodies" && ["min", "max", "base_center", "radius", "length"].includes(key)) return "length";
    if (["g73_retract", "g83_clearance", "g83_retract_above_r", "arc_radius_tolerance"].includes(key)) return "length";
    return "";
  }
  return "length";   // job files: every other number is a length (work offsets, registers, tools, ...)
}

function componentLabel(parentKey, parentLen, index) {
  if (parentKey === "profile") return null;
  if (kVectorKeys.has(parentKey) || (parentLen === 3 && parentKey && /^G/.test(parentKey))) return ["X", "Y", "Z"][index] || `[${index}]`;
  return null;
}

// Label of a leaf relative to its placeholder entry ("G54 X", "cutter diameter",
// "holder profile[1] radius").
function leafLabel(keys, baseLen) {
  const rel = keys.slice(baseLen);
  if (rel.length === 0) return String(keys[keys.length - 1]);
  const parts = [];
  for (let i = 0; i < rel.length; ++i) {
    const k = rel[i];
    if (typeof k === "number") {
      const absParent = keys[baseLen + i - 1];
      const grand = keys[baseLen + i - 2];
      if (grand === "profile") parts.push(k === 0 ? "radius" : "below gauge line");
      else {
        const c = componentLabel(absParent, 3, k);
        if (c) parts.push(c);
        else parts[parts.length - 1] = `${parts[parts.length - 1] || ""}[${k}]`;
      }
    } else parts.push(k);
  }
  if (rel.length && typeof rel[0] === "number" && baseLen > 0) {
    // A placeholder on a vector itself ("work_offsets.G54"): name the vector.
    const c = componentLabel(keys[baseLen - 1], 3, rel[0]);
    if (c) return `${keys[baseLen - 1]} ${parts.join(" ")}`.trim();
  }
  return parts.join(" ").replace(/_/g, " ");
}

// ---- Editor ----

// The file's format version from its "schema" ("hsim.machine/4" -> 4), 0 when it has none.
export function fileVersion(editor) {
  const schema = editor && editor.doc && typeof editor.doc.schema === "string" ? editor.doc.schema : "";
  const m = /^hsim\.(machine|job)\/(\d+)$/.exec(schema);
  return m ? Number(m[2]) : 0;
}

// Creates the editor for one file. `text`: the file as loaded. `fileKind`: "job" | "machine".
// `entryUnits`: "inch" | "mm", the units values are typed in (default: the job file's own units;
// for a machine file, the control's Setting 9 power_up_units).
// Returns {kind, fileUnits, entryUnits, doc, entries, error}. `error` is set (and entries empty)
// when the text is not a JSON object.
export function createEditor(text, fileKind, { entryUnits } = {}) {
  const editor = { kind: fileKind, fileUnits: "mm", entryUnits: "mm", doc: null, entries: [], error: "" };
  let doc;
  try {
    doc = JSON.parse(text);
  } catch (e) {
    editor.error = `${fileKind} file is not JSON: ${e.message}`;
    return editor;
  }
  if (!doc || typeof doc !== "object" || Array.isArray(doc)) {
    editor.error = `${fileKind} file is not a JSON object`;
    return editor;
  }
  editor.doc = doc;
  editor.fileUnits = doc.units === "inch" ? "inch" : "mm";
  const settings = doc.controller_settings || doc.controller_profile;   // version 4 or 3
  const profileUnits = settings && settings.power_up_units;
  editor.entryUnits = entryUnits === "inch" || entryUnits === "mm" ? entryUnits
    : fileKind === "job" ? editor.fileUnits : profileUnits === "inch" ? "inch" : "mm";
  const groups = fileKind === "job" ? kJobGroups : kMachineGroups;
  const list = Array.isArray(doc.placeholders) ? doc.placeholders : [];
  for (const p of list) {
    if (!p || typeof p.field !== "string") continue;
    const keys = parsePath(p.field);
    const group = groups.find((g) => g.test(p.field));
    const entry = {
      id: p.field,
      field: p.field,
      note: typeof p.note === "string" ? p.note : "",
      group: group.id,
      groupTitle: group.title,
      title: entryTitle(doc, keys, p.field),
      confirmed: false,
      leaves: [],
      missing: getAt(doc, keys) === undefined,
    };
    if (!entry.missing) collectLeaves(editor, entry, keys, keys.length, getAt(doc, keys));
    editor.entries.push(entry);
  }
  return editor;
}

function entryTitle(doc, keys, field) {
  if (keys[0] === "tool_library" && typeof keys[2] === "number") {
    const t = getAt(doc, keys.slice(0, 3));
    if (t && Number.isInteger(t.number)) return `T${t.number} (${field})`;
  }
  if (keys[0] === "boring_bars" && typeof keys[1] === "number") {
    const b = getAt(doc, keys.slice(0, 2));
    if (b && Number.isInteger(b.tool)) return `T${b.tool} boring bar (${field})`;
  }
  if (keys[0] === "length_offsets" && keys.length === 2) return `H${keys[1]} (${field})`;
  if (keys[0] === "diameter_offsets" && keys.length === 2) return `D${keys[1]} (${field})`;
  return field;
}

function addLeaf(editor, entry, keys, baseLen, leaf) {
  const unitKind = leaf.unitKind || "";
  entry.leaves.push({
    id: pathString(keys),
    path: keys,
    label: leafLabel(keys, baseLen),
    kind: leaf.kind,
    unitKind,
    unit: unitLabel(editor, unitKind),
    options: leaf.options || null,
    initialText: leaf.text,
    text: leaf.text,
  });
}

function collectLeaves(editor, entry, keys, baseLen, value) {
  const key = keys[keys.length - 1];
  const named = keys.filter((k) => typeof k === "string");
  const lastName = named[named.length - 1];
  // g52_at_start: [x, y, z] or "unset" -> three lengths, all blank while unset.
  if (key === "g52_at_start" && keys.length === 1) {
    for (let i = 0; i < 3; ++i) {
      const v = Array.isArray(value) ? value[i] : undefined;
      addLeaf(editor, entry, [...keys, i], baseLen, { kind: "g52", unitKind: "length", text: typeof v === "number" ? numberText(editor, v, "length") : "" });
    }
    return;
  }
  if (Array.isArray(value)) {
    if (value.length && value.every((v) => typeof v === "string")) {
      addLeaf(editor, entry, keys, baseLen, { kind: "stringList", text: value.join(", ") });
      return;
    }
    value.forEach((v, i) => collectLeaves(editor, entry, [...keys, i], baseLen, v));
    return;
  }
  if (value !== null && typeof value === "object") {
    for (const k of Object.keys(value)) collectLeaves(editor, entry, [...keys, k], baseLen, value[k]);
    return;
  }
  if (typeof key === "string" && kFixed.has(key)) {
    addLeaf(editor, entry, keys, baseLen, { kind: "fixed", text: String(value) });
    return;
  }
  if (typeof key === "string" && kEnums[key] && kEnums[key].includes(value)) {
    addLeaf(editor, entry, keys, baseLen, { kind: "enum", options: kEnums[key].map(String), text: String(value) });
    return;
  }
  // shop_rules.positioning_feed: a feed (mm/min in the file, typed in the entry units) or "unset".
  if (key === "positioning_feed") {
    addLeaf(editor, entry, keys, baseLen, { kind: "numberOrUnset", unitKind: "feed", text: typeof value === "number" ? numberText(editor, value, "feed") : String(value) });
    return;
  }
  if (key === "insert_direction_deg") {
    addLeaf(editor, entry, keys, baseLen, { kind: "numberOrUnset", unitKind: "deg", text: typeof value === "number" ? String(value) : String(value) });
    return;
  }
  if (typeof value === "number") {
    const unitKind = numberUnit(editor.kind, keys);
    const kind = kIntegers.has(lastName) && typeof key === "string" ? "integer" : "number";
    addLeaf(editor, entry, keys, baseLen, { kind, unitKind, text: kind === "integer" ? String(value) : numberText(editor, value, unitKind) });
    return;
  }
  if (typeof value === "boolean") {
    addLeaf(editor, entry, keys, baseLen, { kind: "bool", options: ["true", "false"], text: String(value) });
    return;
  }
  addLeaf(editor, entry, keys, baseLen, { kind: "text", text: String(value) });
}

// File units per entry unit for a unit kind (machine files are mm; lengths and feeds typed in inch
// are multiplied by 25.4). 1 when no conversion applies.
function scaleOf(editor, unitKind) {
  if (unitKind !== "length" && unitKind !== "feed") return 1;
  if (editor.kind === "job") return 1;            // a job file is written in its own units
  return editor.entryUnits === "inch" ? kMmPerInch : 1;
}

function unitLabel(editor, unitKind) {
  const sys = unitSystem(editor.kind === "job" ? editor.fileUnits : editor.entryUnits);
  if (unitKind === "length") return sys.length;
  if (unitKind === "feed") return sys.feed;
  return unitKind;
}

// A file value as entry text: lengths with the control's digits (4 in inch, 3 in mm), feeds with
// the units' feed digits, other numbers as they are.
function numberText(editor, value, unitKind) {
  const scale = scaleOf(editor, unitKind);
  const sys = unitSystem(editor.kind === "job" ? editor.fileUnits : editor.entryUnits);
  const v = value / scale;
  let text;
  if (unitKind === "length") text = v.toFixed(sys.digits);
  else if (unitKind === "feed") text = v.toFixed(sys.feedDigits);
  else text = String(v);
  return /^-0\.?0*$/.test(text) ? text.slice(1) : text;
}

// ---- Editing ----

export function findEntry(editor, entryId) {
  return editor.entries.find((e) => e.id === entryId) || null;
}

export function findLeaf(editor, leafId) {
  for (const e of editor.entries) {
    const l = e.leaves.find((x) => x.id === leafId);
    if (l) return l;
  }
  return null;
}

export function setLeafText(editor, leafId, text) {
  const leaf = findLeaf(editor, leafId);
  if (!leaf) throw new Error(`setup editor: no field ${leafId}`);
  if (leaf.kind === "fixed") return;
  leaf.text = String(text);
}

export function setConfirmed(editor, entryId, confirmed) {
  const entry = findEntry(editor, entryId);
  if (!entry) throw new Error(`setup editor: no placeholder ${entryId}`);
  entry.confirmed = !!confirmed;
}

export function isEdited(leaf) {
  return leaf.text !== leaf.initialText;
}

// The control writes "-15." and "-.5"; accept those and plain numbers.
const kNumber = /^[+-]?(\d+\.?\d*|\.\d+)(e[+-]?\d+)?$/i;

function parseNumber(text) {
  const t = String(text).trim();
  if (!kNumber.test(t)) return null;
  const v = Number(t);
  return Number.isFinite(v) ? v : null;
}

// Value to write for one edited leaf, or {error}.
function leafValue(editor, leaf) {
  const t = leaf.text.trim();
  switch (leaf.kind) {
    case "number":
    case "g52": {
      const v = parseNumber(t);
      if (v === null) return { error: `"${leaf.text}" is not a number` };
      const scale = scaleOf(editor, leaf.unitKind);
      // Inch entries have at most 4 decimals; x 25.4 adds at most one more. Rounding to 1e-9 mm
      // removes binary noise only.
      return { value: scale === 1 ? v : Number((v * scale).toFixed(9)) };
    }
    case "integer": {
      const v = parseNumber(t);
      if (v === null || !Number.isInteger(v)) return { error: `"${leaf.text}" is not a whole number` };
      return { value: v };
    }
    case "numberOrUnset": {
      if (t === "unset") return { value: "unset" };
      const v = parseNumber(t);
      if (v === null) return { error: `"${leaf.text}" is not a number or "unset"` };
      const scale = scaleOf(editor, leaf.unitKind);   // 1 except feeds and lengths typed in inch
      return { value: scale === 1 ? v : Number((v * scale).toFixed(9)) };
    }
    case "enum":
    case "bool": {
      if (!leaf.options.includes(t)) return { error: `"${leaf.text}" is not one of ${leaf.options.join(", ")}` };
      return { value: t === "true" ? true : t === "false" ? false : t };
    }
    case "stringList":
      return { value: t ? t.split(",").map((s) => s.trim()).filter((s) => s) : [] };
    case "text":
      return { value: leaf.text };
    default:
      return { error: "not editable" };
  }
}

// Writes the edited file. Returns {text, errors: [{entryId, leafId, message}], removed: [fields],
// kept: [fields]}; `text` is null when there are errors (nothing is written then).
export function buildFile(editor) {
  if (!editor.doc) return { text: null, errors: [{ entryId: "", leafId: "", message: editor.error }], removed: [], kept: [] };
  const doc = JSON.parse(JSON.stringify(editor.doc));
  const errors = [];
  const removed = [];
  const kept = [];
  for (const entry of editor.entries) {
    const g52 = entry.leaves.filter((l) => l.kind === "g52");
    if (g52.length) {
      // All three or none: none keeps "unset".
      const blank = g52.filter((l) => l.text.trim() === "");
      const changed = g52.some(isEdited);
      if (blank.length === 3) {
        if (changed) setAt(doc, ["g52_at_start"], "unset");
        if (entry.confirmed) errors.push({ entryId: entry.id, leafId: g52[0].id, message: "g52_at_start: enter X, Y and Z (usually 0, 0, 0) before confirming" });
      } else if (blank.length) {
        errors.push({ entryId: entry.id, leafId: blank[0].id, message: "g52_at_start: enter all of X, Y and Z" });
      } else if (changed) {
        const values = g52.map((l) => leafValue(editor, l));
        const bad = values.findIndex((v) => v.error);
        if (bad >= 0) errors.push({ entryId: entry.id, leafId: g52[bad].id, message: `${g52[bad].id}: ${values[bad].error}` });
        else setAt(doc, ["g52_at_start"], values.map((v) => v.value));
      }
    }
    for (const leaf of entry.leaves) {
      if (leaf.kind === "g52" || leaf.kind === "fixed" || !isEdited(leaf)) continue;
      const r = leafValue(editor, leaf);
      if (r.error) errors.push({ entryId: entry.id, leafId: leaf.id, message: `${leaf.id}: ${r.error}` });
      else setAt(doc, leaf.path, r.value);
    }
    if (entry.confirmed && !entry.missing) removed.push(entry.field);
    else kept.push(entry.field);
  }
  if (Array.isArray(doc.placeholders)) {
    doc.placeholders = doc.placeholders.filter((p) => !(p && removed.includes(p.field)));
  }
  return { text: errors.length ? null : formatJson(doc), errors, removed, kept };
}

// ---- Writing JSON ----

// Compact, diff-friendly JSON in the style of the fixture files: a value that fits on one line
// (<= 100 columns) stays on one line, others open one level per line. Numbers are JavaScript's
// shortest round-trip form.
export function formatJson(value) {
  return fmt(value, "") + "\n";
}

function fmt(value, indent) {
  const flat = JSON.stringify(value);
  if (value === null || typeof value !== "object" || flat.length + indent.length <= 100) return flatJson(value);
  const inner = indent + "  ";
  if (Array.isArray(value)) {
    if (!value.length) return "[]";
    return "[\n" + value.map((v) => inner + fmt(v, inner)).join(",\n") + "\n" + indent + "]";
  }
  const keys = Object.keys(value);
  if (!keys.length) return "{}";
  return "{\n" + keys.map((k) => inner + JSON.stringify(k) + ": " + fmt(value[k], inner)).join(",\n") + "\n" + indent + "}";
}

// One-line JSON with a space after ':' and ',' (as in the fixture files).
function flatJson(value) {
  if (value === null || typeof value !== "object") return JSON.stringify(value);
  if (Array.isArray(value)) return "[" + value.map(flatJson).join(", ") + "]";
  return "{" + Object.keys(value).map((k) => JSON.stringify(k) + ": " + flatJson(value[k])).join(", ") + "}";
}

// ---- Groups, reader errors, checklist ----

// Entries in control-screen order: [{id, title, entries}].
export function groupsOf(editor) {
  const groups = editor.kind === "job" ? kJobGroups : kMachineGroups;
  return groups
    .map((g) => ({ id: g.id, title: g.title, entries: editor.entries.filter((e) => e.group === g.id) }))
    .filter((g) => g.entries.length);
}

// Splits an engine reader message ("job: tool_library.tools[0].stick_out: exceeds ...") into
// {file, path, message}. `path` is "" when the message names no field.
export function readerError(message) {
  const m = /^(machine|job): (.*)$/.exec(String(message || ""));
  if (!m) return { file: "", path: "", message: String(message || "") };
  const rest = m[2];
  const colon = rest.indexOf(": ");
  const head = colon >= 0 ? rest.slice(0, colon) : "";
  // A field path: identifiers, dots, [n], and "G154 P1"-style work offset codes.
  if (head && /^[A-Za-z_][\w]*(\[\d+\]|\.[\w]+(?: P\d+)?)*$/.test(head) && head !== "schema") {
    return { file: m[1], path: head, message: rest.slice(colon + 2) };
  }
  return { file: m[1], path: "", message: rest };
}

// The placeholder entry and field that a reader path points into (the deepest match), for
// highlighting: {entry, leaf} (either may be null).
export function locatePath(editor, path) {
  if (!path) return { entry: null, leaf: null };
  let best = null;
  for (const e of editor.entries) {
    for (const l of e.leaves) if (l.id === path || path.startsWith(l.id + ".") || path.startsWith(l.id + "[")) return { entry: e, leaf: l };
    if (path === e.field || path.startsWith(e.field + ".") || path.startsWith(e.field + "[") || e.field.startsWith(path + ".") || e.field.startsWith(path + "[")) best = best || e;
  }
  return { entry: best, leaf: null };
}

// Rows of the printable checklist for the given editors (machine and/or job), one line per value:
// [{file, groupTitle, entries: [{field, title, note, lines: [{label, unit, current, options}]}]}].
// `current` is the file's value as entry text, shown small so the machinist can tell a template
// guess from a reading.
export function checklist(editors) {
  const out = [];
  for (const ed of editors) {
    if (!ed || !ed.doc) continue;
    for (const g of groupsOf(ed)) {
      out.push({
        file: ed.kind,
        groupTitle: g.title,
        entries: g.entries.map((e) => ({
          field: e.field,
          title: e.title,
          note: e.note,
          lines: e.leaves.filter((l) => l.kind !== "fixed").map((l) => ({ label: l.label, unit: l.unit, current: l.initialText, options: l.options })),
        })),
      });
    }
  }
  return out;
}

// Plain-text checklist (also the source of the printable page's content in tests).
export function checklistText(editors) {
  const lines = ["DATA TO COLLECT AT THE MACHINE", ""];
  for (const g of checklist(editors)) {
    lines.push(`[${g.file} file] ${g.groupTitle}`);
    for (const e of g.entries) {
      lines.push(`  ${e.title}`);
      if (e.note) lines.push(`    ${e.note}`);
      for (const l of e.lines) {
        const choose = l.options ? `, one of: ${l.options.join(" / ")}` : "";
        lines.push(`    [ ] ${l.label}: ____________ ${l.unit}   (file now: ${l.current || "unset"}${choose})`);
      }
    }
    lines.push("");
  }
  return lines.join("\n");
}
