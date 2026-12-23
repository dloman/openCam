// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
//
// Turns the engine's per-motion arrays (hsim result version 3, decoded by result_model.js) into
// flat buffers for drawing the toolpath and for playback. Pure functions, no DOM, no three.js:
// runs in the browser and under node tests.
//
// Times come from the engine (motion/t0, motion/t1: display pacing from feeds and rapid rates,
// see app/core_api/web/hsim_scene.h; not a cycle-time estimate until task V8). A result without
// them is paced here at a fixed display rate.
//
// Frame: when the engine placed the work offsets on the machine (header.machine.workOffsets
// with partZero), path positions are in the workpiece link's home frame (program point +
// partZero of the motion's work offset) so the path rides on the table; otherwise they are
// work coordinates. stateAt() returns the tool tip in both.
import { arrayOf } from "./result_model.js";

export const MotionKind = Object.freeze({ RAPID: 0, FEED: 1, ARC: 2, HOME: 3 });

// Segment colour classes used by renderers.
export const SegmentKind = Object.freeze({ RAPID: 0, FEED: 1, ARC: 2, CYCLE_FEED: 3, CYCLE_RAPID: 4 });

const kDisplayRapid = 15000; // mm/min, pacing only when the engine gave no times
const kChordTolerance = 0.01; // mm

function finite3(a, b, c) {
  return Number.isFinite(a) && Number.isFinite(b) && Number.isFinite(c);
}

// Points along an arc (excluding the start point), following the interpreter's plane mapping.
export function tessellateArc(from, to, center, plane, ccw) {
  // (u, v) in plane, w along the helix axis. XY: (x, y, z); XZ (G18): (z, x, y); YZ: (y, z, x).
  const split = (p) => (plane === 0 ? [p[0], p[1], p[2]] : plane === 1 ? [p[2], p[0], p[1]] : [p[1], p[2], p[0]]);
  const join = (u, v, w) => (plane === 0 ? [u, v, w] : plane === 1 ? [v, w, u] : [w, u, v]);
  const [su, sv, sw] = split(from);
  const [eu, ev, ew] = split(to);
  const [cu, cv] = split(center);
  const r = Math.hypot(su - cu, sv - cv);
  const a0 = Math.atan2(sv - cv, su - cu);
  const a1 = Math.atan2(ev - cv, eu - cu);
  let sweep = a1 - a0;
  if (ccw) {
    while (sweep <= 1e-12) sweep += 2 * Math.PI;
  } else {
    while (sweep >= -1e-12) sweep -= 2 * Math.PI;
  }
  const step = r > kChordTolerance ? 2 * Math.acos(1 - kChordTolerance / r) : Math.PI / 2;
  const n = Math.min(720, Math.max(4, Math.ceil(Math.abs(sweep) / step)));
  const pts = [];
  for (let i = 1; i <= n; ++i) {
    const t = i / n;
    if (i === n) {
      pts.push([to[0], to[1], to[2]]);
    } else {
      const a = a0 + sweep * t;
      pts.push(join(cu + r * Math.cos(a), cv + r * Math.sin(a), sw + (ew - sw) * t));
    }
  }
  return pts;
}

// Offset (partZero) per work-offset index, or null to draw in work coordinates.
function frameOffsets(header) {
  const m = header && header.machine;
  if (!m || !m.drawn || !Array.isArray(m.workOffsets)) return null;
  return m.workOffsets.map((w) => (Array.isArray(w.partZero) && w.partZero.every(Number.isFinite) ? w.partZero : null));
}

// Builds playback/draw buffers from a decoded result. Motions with an unknown endpoint (NaN) are
// kept in the timeline with zero segments so motion indices stay aligned with the engine.
export function buildPath(result) {
  const kind = arrayOf(result, "motion/kind", Uint8Array);
  const flags = arrayOf(result, "motion/flags", Uint8Array);
  const plane = arrayOf(result, "motion/plane", Uint8Array);
  const line = arrayOf(result, "motion/line", Int32Array);
  const wcs = arrayOf(result, "motion/wcs", Int32Array);
  const feed = arrayOf(result, "motion/feed");
  const from = arrayOf(result, "motion/from");
  const to = arrayOf(result, "motion/to");
  const center = arrayOf(result, "motion/center");
  const t0 = arrayOf(result, "motion/t0", Float64Array);
  const t1 = arrayOf(result, "motion/t1", Float64Array);
  const n = line.length;
  const engineTimes = t0.length === n && t1.length === n;
  const offsets = frameOffsets(result.header);

  const pos = [];
  const kinds = [];
  const motionSegStart = new Uint32Array(n + 1);
  const motionStart = new Float64Array(n);
  const motionEnd = new Float64Array(n);
  const motionOffset = new Float64Array(3 * n);
  const min = [Infinity, Infinity, Infinity];
  const max = [-Infinity, -Infinity, -Infinity];
  let time = 0;

  const grow = (p) => {
    for (let k = 0; k < 3; ++k) {
      min[k] = Math.min(min[k], p[k]);
      max[k] = Math.max(max[k], p[k]);
    }
  };

  for (let i = 0; i < n; ++i) {
    motionSegStart[i] = kinds.length;
    const off = (offsets && offsets[wcs[i]]) || [0, 0, 0];
    motionOffset.set(off, 3 * i);
    const k = kind[i];
    const cycle = (flags[i] & 2) !== 0;
    const a = [from[3 * i], from[3 * i + 1], from[3 * i + 2]];
    const b = [to[3 * i], to[3 * i + 1], to[3 * i + 2]];
    const drawable = k !== MotionKind.HOME && finite3(...a) && finite3(...b);
    let length = 0;
    if (drawable) {
      const pts =
        k === MotionKind.ARC
          ? tessellateArc(a, b, [center[3 * i], center[3 * i + 1], center[3 * i + 2]], plane[i], (flags[i] & 1) !== 0)
          : [b];
      const segKind =
        k === MotionKind.RAPID
          ? cycle ? SegmentKind.CYCLE_RAPID : SegmentKind.RAPID
          : k === MotionKind.ARC ? SegmentKind.ARC : cycle ? SegmentKind.CYCLE_FEED : SegmentKind.FEED;
      let prev = [a[0] + off[0], a[1] + off[1], a[2] + off[2]];
      for (const p of pts) {
        const q = [p[0] + off[0], p[1] + off[1], p[2] + off[2]];
        pos.push(prev[0], prev[1], prev[2], q[0], q[1], q[2]);
        kinds.push(segKind);
        length += Math.hypot(q[0] - prev[0], q[1] - prev[1], q[2] - prev[2]);
        grow(prev);
        grow(q);
        prev = q;
      }
    }
    if (engineTimes) {
      motionStart[i] = t0[i];
      motionEnd[i] = t1[i];
    } else {
      motionStart[i] = time;
      const rate = k === MotionKind.RAPID ? kDisplayRapid : feed[i] > 0 ? feed[i] : kDisplayRapid;
      time += (length / rate) * 60;
      motionEnd[i] = time;
    }
  }
  motionSegStart[n] = kinds.length;
  const timing = result.header && result.header.timing;
  const total = Math.max(n ? motionEnd[n - 1] : 0, timing && Number.isFinite(timing.totalSeconds) ? timing.totalSeconds : 0);
  return {
    positions: new Float32Array(pos),
    kinds: Uint8Array.from(kinds),
    motionSegStart,
    motionStart,
    motionEnd,
    motionOffset,
    total,
    motionCount: n,
    frame: offsets ? "workpiece" : "wcs",
    bounds: { min, max, empty: !(min[0] <= max[0]) },
  };
}

// Index of the motion that owns time t: the last motion starting at or before t (-1 before the
// first motion starts). A motion owns its run and any pause after it (tool change).
export function motionAt(path, t) {
  const s = path.motionStart;
  if (path.motionCount === 0 || t < s[0]) return -1;
  let lo = 0;
  let hi = path.motionCount - 1;
  while (lo < hi) {
    const mid = (lo + hi + 1) >> 1;
    if (s[mid] <= t) lo = mid;
    else hi = mid - 1;
  }
  return lo;
}

// Drawn segment count and tool tip position at time t. `tool` is in the path frame, `toolWcs` in
// the work coordinates of the motion.
export function stateAt(path, t) {
  if (path.motionCount === 0) return { segments: 0, tool: null, toolWcs: null, motion: -1 };
  const i = motionAt(path, t);
  if (i < 0) return { segments: 0, tool: null, toolWcs: null, motion: -1 };
  const s0 = path.motionSegStart[i];
  const s1 = path.motionSegStart[i + 1];
  const off = path.motionOffset.subarray(3 * i, 3 * i + 3);
  const wcsOf = (p) => (p ? [p[0] - off[0], p[1] - off[1], p[2] - off[2]] : null);
  const t0 = path.motionStart[i];
  const t1 = path.motionEnd[i];
  if (s1 === s0) {
    // Not drawable: hold the previous end point.
    const tool = s0 > 0 ? Array.from(path.positions.subarray(s0 * 6 - 3, s0 * 6)) : null;
    return { segments: s0, tool, toolWcs: wcsOf(tool), motion: i };
  }
  const f = t >= t1 ? 1 : t1 > t0 ? Math.max(0, (t - t0) / (t1 - t0)) : 1;
  if (f >= 1) {
    const tool = Array.from(path.positions.subarray(s1 * 6 - 3, s1 * 6));
    return { segments: s1, tool, toolWcs: wcsOf(tool), motion: i };
  }
  const exact = s0 + f * (s1 - s0);
  const seg = Math.min(s1 - 1, Math.floor(exact));
  const g = exact - seg;
  const p = path.positions;
  const b = seg * 6;
  const tool = [p[b] + (p[b + 3] - p[b]) * g, p[b + 1] + (p[b + 4] - p[b + 1]) * g, p[b + 2] + (p[b + 5] - p[b + 2]) * g];
  return { segments: seg, partial: { from: [p[b], p[b + 1], p[b + 2]], to: tool }, tool, toolWcs: wcsOf(tool), motion: i };
}
