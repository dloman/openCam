// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
//
// Decodes an hsim result (C API version 3, app/core_api/web/hsim_api.h): the JSON header plus the
// binary blob of named typed arrays it describes, and applies a re-estimated cycle time
// (hsim_retime, revision 1) to a decoded result. Pure functions, no DOM: runs in the browser
// worker, the UI, and under Node.js tests.
//
// Fail closed: a blob that does not match its table (bad type, misaligned or out-of-range array,
// overlapping arrays, wrong size) throws; the caller shows the run as "cannot verify".

export const kApiVersion = 3;
// Revision 1 added cycleTime, hsim_retime, severity "info" and the setup-panel data. Revision 2:
// the machine timeline is V4's swept paths, ghost paths (machinePath/*), issue contact points,
// offset changes, G53 / G43 / local shift per motion. Older engines still decode; the UI then hides
// what they do not provide.
export const kApiRevision = 2;

// Issue severities the UI knows. "info" (interpreter notes) never affects the status; any other
// unknown severity is shown as "cannot verify" (fail closed).
export const kSeverities = Object.freeze(["error", "cannot_verify", "warning", "info"]);
export function severityOf(issue) {
  return kSeverities.includes(issue && issue.severity) ? issue.severity : "cannot_verify";
}

const kTypes = {
  u8: Uint8Array,
  i32: Int32Array,
  u32: Uint32Array,
  f32: Float32Array,
  f64: Float64Array,
};

// Returns {header, arrays: Map<name, TypedArray>}. Arrays are views into `data` (no copy).
export function decodeResult(header, data) {
  if (!header || typeof header !== "object") throw new Error("result: no header");
  const buffer = data instanceof ArrayBuffer ? data : data && data.buffer;
  const byteOffset = data instanceof ArrayBuffer ? 0 : (data && data.byteOffset) || 0;
  const byteLength = data instanceof ArrayBuffer ? data.byteLength : (data && data.byteLength) || 0;
  const table = header.binary || { byteLength: 0, arrays: [] };
  if (table.byteLength !== byteLength) {
    throw new Error(`result: blob is ${byteLength} bytes, header says ${table.byteLength}`);
  }
  const arrays = new Map();
  let end = 0;
  for (const a of table.arrays || []) {
    const T = kTypes[a.type];
    if (!T) throw new Error(`result: array ${a.name}: unknown type ${a.type}`);
    if (!Number.isInteger(a.offset) || !Number.isInteger(a.length) || a.offset < end || a.length < 0) {
      throw new Error(`result: array ${a.name}: bad offset or length`);
    }
    if (a.offset % 8 !== 0) throw new Error(`result: array ${a.name}: misaligned`);
    const bytes = a.length * T.BYTES_PER_ELEMENT;
    if (a.offset + bytes > byteLength) throw new Error(`result: array ${a.name}: past the end of the blob`);
    if (arrays.has(a.name)) throw new Error(`result: array ${a.name}: twice`);
    if ((byteOffset + a.offset) % T.BYTES_PER_ELEMENT !== 0) {
      // A Uint8Array view at an odd offset of its buffer: copy so the typed view is aligned.
      arrays.set(a.name, new T(buffer.slice(byteOffset + a.offset, byteOffset + a.offset + bytes)));
    } else {
      arrays.set(a.name, new T(buffer, byteOffset + a.offset, a.length));
    }
    end = a.offset + bytes;
  }
  return { header, arrays };
}

// Typed array `name`, or an empty array of `Type` if the result has none.
export function arrayOf(result, name, Type = Float32Array) {
  const a = result && result.arrays && result.arrays.get(name);
  return a || new Type(0);
}

// Mesh named in the header ("body/0", "tool/1/flutes", "stock/2"): {positions, indices}, or
// null if the result does not carry it or its indices point past its vertices.
export function meshOf(result, name) {
  const positions = result.arrays.get(name + "/positions");
  const indices = result.arrays.get(name + "/indices");
  if (!positions || !indices || positions.length % 3 !== 0 || indices.length % 3 !== 0) return null;
  const vertexCount = positions.length / 3;
  for (let i = 0; i < indices.length; ++i) if (indices[i] >= vertexCount) return null;
  return { positions, indices };
}

// Motion count of the result (0 when the interpreter did not run).
export function motionCount(result) {
  return arrayOf(result, "motion/line", Int32Array).length;
}

// A run result the UI can show when anything failed before a valid result existed.
// `kind`: the issue kind ("engine", or "cancelled" for a check the user cancelled). Always
// "cannot verify".
export function failureResult(message, kind = "engine") {
  return decodeResult(
    {
      apiVersion: kApiVersion,
      status: "cannot verify",
      summary: message,
      programs: [""],
      motionCount: 0,
      issues: [{ stage: "input", kind, severity: "cannot_verify", program: "", line: 0, message }],
      assumptions: [],
      binary: { byteLength: 0, arrays: [] },
    },
    new ArrayBuffer(0),
  );
}

// Checks the parts of a header the UI relies on. Returns an error message, or "" when usable.
export function headerProblem(header) {
  const statuses = new Set(["verified", "issues found", "cannot verify"]);
  if (!header || typeof header !== "object") return "unreadable engine result";
  if (header.apiVersion !== kApiVersion) return `engine API version ${header.apiVersion}, app expects ${kApiVersion}`;
  if (!statuses.has(header.status)) return "unreadable engine result (status)";
  if (header.apiRevision !== undefined && !Number.isInteger(header.apiRevision)) return "unreadable engine result (revision)";
  if (!Array.isArray(header.issues)) return "unreadable engine result (issues)";
  return "";
}

// ---- Re-estimated cycle time (hsim_retime) ----

// Monotone map from the times of one estimate (oldT0/oldT1 per motion, oldTotal) to another
// (newT0/newT1, newTotal). Inside a motion: linear between its start and end. Between motions
// (tool changes, dwells, spindle events): shifted, scaled if the gap changed. Overrides change
// motion durations only, so gaps keep their length. Display only.
export function timeMap(oldT0, oldT1, newT0, newT1, oldTotal, newTotal) {
  const n = oldT0.length;
  if (oldT1.length !== n || newT0.length !== n || newT1.length !== n) throw new Error("retime: motion counts differ");
  const lin = (t, a, b, c, d) => (b > a ? c + ((t - a) / (b - a)) * (d - c) : t <= a ? c : d);
  return (t) => {
    if (!Number.isFinite(t)) return t;
    if (n === 0) return lin(t, 0, oldTotal, 0, newTotal);
    if (t <= oldT0[0]) return lin(t, 0, oldT0[0], 0, newT0[0]);
    // Last motion starting at or before t.
    let lo = 0;
    let hi = n - 1;
    while (lo < hi) {
      const mid = (lo + hi + 1) >> 1;
      if (oldT0[mid] <= t) lo = mid;
      else hi = mid - 1;
    }
    if (t <= oldT1[lo]) return lin(t, oldT0[lo], oldT1[lo], newT0[lo], newT1[lo]);
    const gapEnd = lo + 1 < n ? oldT0[lo + 1] : Math.max(oldTotal, oldT1[lo]);
    const newGapEnd = lo + 1 < n ? newT0[lo + 1] : Math.max(newTotal, newT1[lo]);
    return Math.min(newGapEnd, lin(t, oldT1[lo], gapEnd, newT1[lo], newGapEnd));
  };
}

// Applies a decoded hsim_retime result to a decoded run result: returns a NEW decoded result whose
// header carries the new cycleTime and whose times (motion/t0, motion/t1, timeline, tool changes,
// stock snapshots, issue times, timing.totalSeconds) follow the new estimate. Issues, status and
// geometry are the run's, unchanged. Throws (fail closed: keep the old result) when the retime is
// not ok or does not match the run.
export function applyRetime(result, retime) {
  const rh = retime && retime.header;
  if (!rh || rh.ok !== true || !rh.cycleTime || rh.cycleTime.available !== true) {
    throw new Error("retime: " + ((rh && (rh.error || (rh.cycleTime && rh.cycleTime.error))) || "not available"));
  }
  const oldT0 = arrayOf(result, "motion/t0", Float64Array);
  const oldT1 = arrayOf(result, "motion/t1", Float64Array);
  const newT0 = arrayOf(retime, "motion/t0", Float64Array);
  const newT1 = arrayOf(retime, "motion/t1", Float64Array);
  if (rh.motionCount !== oldT0.length || newT0.length !== oldT0.length) throw new Error("retime: motion counts differ");
  const h = result.header;
  const oldTotal = (h.timing && h.timing.totalSeconds) || (oldT1.length ? oldT1[oldT1.length - 1] : 0);
  const newTotal = rh.cycleTime.totalSeconds;
  const map = timeMap(oldT0, oldT1, newT0, newT1, oldTotal, newTotal);
  const arrays = new Map(result.arrays);
  arrays.set("motion/t0", Float64Array.from(newT0));
  arrays.set("motion/t1", Float64Array.from(newT1));
  for (const name of ["timeline/t0", "timeline/t1", "machinePath/t0"]) {
    const a = result.arrays.get(name);
    if (a) arrays.set(name, a.map(map));
  }
  const header = {
    ...h,
    cycleTime: rh.cycleTime,
    timing: h.timing ? { ...h.timing, totalSeconds: Math.max(newTotal, newT1.length ? newT1[newT1.length - 1] : 0) } : h.timing,
    issues: h.issues.map((i) => (Number.isFinite(i.time) ? { ...i, time: map(i.time) } : i)),
    toolChanges: (h.toolChanges || []).map((c) => ({ ...c, time: map(c.time) })),
    stockSnapshots: (h.stockSnapshots || []).map((s) => ({ ...s, time: map(s.time) })),
  };
  return { header, arrays };
}
