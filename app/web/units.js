// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
//
// Display units for the hsim UI. The engine works in mm and mm/min only (CLAUDE.md rule 4); this
// is the one place values are converted for showing, at the UI boundary. The shop's Haas control
// is in inch (Setting 9), so readouts can show inch with the control's four decimals. Pure
// functions, no DOM: used by app.js and the Node.js tests.

export const kMmPerInch = 25.4;

// Unit systems: digits as the control shows them (Haas: 4 decimals in inch, 3 in mm).
const kSystems = {
  mm: { name: "mm", length: "mm", feed: "mm/min", scale: 1, digits: 3, feedDigits: 0 },
  inch: { name: "inch", length: "in", feed: "in/min", scale: 1 / kMmPerInch, digits: 4, feedDigits: 1 },
};

export function unitSystem(name) {
  return kSystems[name] || kSystems.mm;
}

// Length (mm) as text in `system`, without the unit: "1.0000". "—" for non-finite.
export function lengthText(mm, system, digits) {
  const s = unitSystem(system && system.name ? system.name : system);
  if (!Number.isFinite(mm)) return "—";
  const v = mm * s.scale;
  const text = v.toFixed(digits === undefined ? s.digits : digits);
  return /^-0\.?0*$/.test(text) ? text.slice(1) : text;   // no "-0.0000"
}

// Length with its unit: "1.0000 in".
export function lengthWithUnit(mm, system, digits) {
  const s = unitSystem(system && system.name ? system.name : system);
  return `${lengthText(mm, s, digits)} ${s.length}`;
}

// Point [x, y, z] in mm as "X1.0000 Y2.0000 Z-3.0000".
export function pointText(p, system, letters = ["X", "Y", "Z"]) {
  if (!Array.isArray(p) && !(p && p.length === 3)) return "—";
  return letters.map((a, k) => `${a}${lengthText(p[k], system)}`).join(" ");
}

// Feed (mm/min) as text with unit; "rapid" for 0.
export function feedText(mmPerMin, system) {
  const s = unitSystem(system && system.name ? system.name : system);
  if (!(mmPerMin > 0)) return "rapid";
  return `${(mmPerMin * s.scale).toFixed(s.feedDigits)} ${s.feed}`;
}

// Seconds as "1:02:03" / "2:03" / "12.3 s".
export function durationText(seconds) {
  if (!Number.isFinite(seconds)) return "—";
  if (seconds < 60) return `${seconds.toFixed(1)} s`;
  const total = Math.round(seconds);
  const h = Math.floor(total / 3600);
  const m = Math.floor((total % 3600) / 60);
  const sec = total % 60;
  const pad = (v) => String(v).padStart(2, "0");
  return h > 0 ? `${h}:${pad(m)}:${pad(sec)}` : `${m}:${pad(sec)}`;
}

// The unit system to start with: inch when the job file was written in inch or the control is in
// inch (Setting 9), else mm.
export function defaultSystem(jobUnits, controlUnits) {
  return jobUnits === "inch" || controlUnits === "inch" ? "inch" : "mm";
}

// "units" of a job file text ("mm" | "inch" | "" when unreadable). Display only: the engine reads
// the file itself and converts inch values at load.
export function jobUnitsOf(jobText) {
  try {
    const u = JSON.parse(jobText).units;
    return u === "inch" || u === "mm" ? u : "";
  } catch {
    return "";
  }
}
