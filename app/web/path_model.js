// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
//
// Turns the engine's motion list (hsim result JSON, see app/core_api/web/hsim_api.h) into flat
// buffers for drawing and playback. Pure functions, no DOM, no three.js: runs in the browser and
// under node tests.
//
// Display only: rapid speed here is for playback pacing, not a cycle-time estimate (task V8).

export const MotionKind = Object.freeze({ RAPID: 0, FEED: 1, ARC: 2, HOME: 3 });

// Segment colour classes used by renderers.
export const SegmentKind = Object.freeze({ RAPID: 0, FEED: 1, ARC: 2, CYCLE_FEED: 3, CYCLE_RAPID: 4 });

const kDisplayRapid = 15000; // mm/min, playback pacing only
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

// Builds playback/draw buffers from a result. Motions with an unknown endpoint (null) are kept in
// the timeline with zero segments so motion indices stay aligned with the engine.
export function buildPath(result) {
  const motions = (result && result.motions) || [];
  const pos = [];
  const kinds = [];
  const segMotion = [];
  const motionSegStart = new Uint32Array(motions.length + 1);
  const motionTime = new Float64Array(motions.length + 1);
  const lineFirstMotion = new Map();
  const min = [Infinity, Infinity, Infinity];
  const max = [-Infinity, -Infinity, -Infinity];
  let time = 0;

  const grow = (p) => {
    for (let k = 0; k < 3; ++k) {
      min[k] = Math.min(min[k], p[k]);
      max[k] = Math.max(max[k], p[k]);
    }
  };

  for (let i = 0; i < motions.length; ++i) {
    const m = motions[i];
    const [kind, line, , feed, x0, y0, z0, x1, y1, z1, cx, cy, cz, plane, ccw, cycle] = m;
    motionSegStart[i] = kinds.length;
    if (!lineFirstMotion.has(line)) lineFirstMotion.set(line, i);
    const drawable = kind !== MotionKind.HOME && finite3(x0, y0, z0) && finite3(x1, y1, z1);
    if (drawable) {
      const from = [x0, y0, z0];
      const to = [x1, y1, z1];
      const pts = kind === MotionKind.ARC ? tessellateArc(from, to, [cx, cy, cz], plane, ccw === 1) : [to];
      let prev = from;
      let length = 0;
      const segKind =
        kind === MotionKind.RAPID
          ? cycle ? SegmentKind.CYCLE_RAPID : SegmentKind.RAPID
          : kind === MotionKind.ARC ? SegmentKind.ARC : cycle ? SegmentKind.CYCLE_FEED : SegmentKind.FEED;
      for (const p of pts) {
        pos.push(prev[0], prev[1], prev[2], p[0], p[1], p[2]);
        kinds.push(segKind);
        segMotion.push(i);
        length += Math.hypot(p[0] - prev[0], p[1] - prev[1], p[2] - prev[2]);
        grow(prev);
        grow(p);
        prev = p;
      }
      const rate = kind === MotionKind.RAPID ? kDisplayRapid : feed > 0 ? feed : kDisplayRapid;
      time += (length / rate) * 60;
    }
    motionTime[i + 1] = time;
  }
  motionSegStart[motions.length] = kinds.length;
  return {
    positions: new Float32Array(pos),
    kinds: Uint8Array.from(kinds),
    segMotion: Uint32Array.from(segMotion),
    motionSegStart,
    motionTime,
    lineFirstMotion,
    motionCount: motions.length,
    bounds: { min, max, empty: !(min[0] <= max[0]) },
  };
}

// Index of the motion running at time t (0..motionCount-1), by binary search on motionTime.
export function motionAt(path, t) {
  const mt = path.motionTime;
  let lo = 0;
  let hi = path.motionCount - 1;
  if (hi < 0) return -1;
  while (lo < hi) {
    const mid = (lo + hi) >> 1;
    if (mt[mid + 1] <= t) lo = mid + 1;
    else hi = mid;
  }
  return lo;
}

// Drawn segment count and tool tip position at time t.
export function stateAt(path, t) {
  const total = path.motionTime[path.motionCount] || 0;
  if (path.motionCount === 0) return { segments: 0, tool: null, motion: -1 };
  if (t >= total) {
    const last = path.positions.length;
    const tool = last ? Array.from(path.positions.subarray(last - 3, last)) : null;
    return { segments: path.kinds.length, tool, motion: path.motionCount - 1 };
  }
  const i = motionAt(path, t);
  const s0 = path.motionSegStart[i];
  const s1 = path.motionSegStart[i + 1];
  const t0 = path.motionTime[i];
  const t1 = path.motionTime[i + 1];
  if (s1 === s0) {
    // Not drawable: hold the previous end point.
    const tool = s0 > 0 ? Array.from(path.positions.subarray(s0 * 6 - 3, s0 * 6)) : null;
    return { segments: s0, tool, motion: i };
  }
  const f = t1 > t0 ? (t - t0) / (t1 - t0) : 1;
  const exact = s0 + f * (s1 - s0);
  const seg = Math.min(s1 - 1, Math.floor(exact));
  const g = exact - seg;
  const p = path.positions;
  const b = seg * 6;
  const tool = [p[b] + (p[b + 3] - p[b]) * g, p[b + 1] + (p[b + 4] - p[b + 1]) * g, p[b + 2] + (p[b + 5] - p[b + 2]) * g];
  return { segments: seg, partial: { from: [p[b], p[b + 1], p[b + 2]], to: tool }, tool, motion: i };
}
