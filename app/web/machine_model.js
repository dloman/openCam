// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
//
// Machine pose for the viewer: samples the engine's machine timeline (joint values X/Y/Z over
// time, hsim result version 3, see app/core_api/web/hsim_scene.h) and turns joint values into
// link translations along the kinematic chain (RFC 0007 tree: each link moves by its joint's
// axis * value, plus everything its parents move). Pure functions, no DOM, no three.js.
//
// Display only: what the machine is shown doing. Issues and the verdict come from the engine.
import { arrayOf } from "./result_model.js";

export const TimelineKind = Object.freeze({
  RAPID: 0,
  FEED: 1,
  ARC: 2,
  HOME: 3,
  TOOL_CHANGE_MOVE: 4,
  TOOL_SWAP: 5,
  MACHINE_COORDINATES: 6, // G53 (revision 2)
});

// Kinds of machine-path segments ("machinePath/kind", revision 2).
export const MachinePathKind = Object.freeze({ HOME: 0, MACHINE_COORDINATES: 1, TOOL_CHANGE_MOVE: 2, ALTERNATE: 3 });

// V4's swept paths the backplot cannot show (G28, G53, M06 moves) and the alternates it swept
// for the same moves (dog-leg rapids, G28 Z first): tool-tip segments in the workpiece frame,
// sorted by t0 (the time from which each is drawn). count 0 when the result has none or the
// arrays do not agree (fail closed for the display: nothing drawn).
export function createMachinePaths(result) {
  const t0 = arrayOf(result, "machinePath/t0", Float64Array);
  const mp = {
    positions: arrayOf(result, "machinePath/positions"),
    t0,
    motion: arrayOf(result, "machinePath/motion", Int32Array),
    kind: arrayOf(result, "machinePath/kind", Uint8Array),
    count: t0.length,
  };
  let sorted = true;
  for (let i = 1; i < t0.length && sorted; ++i) sorted = t0[i] >= t0[i - 1];
  if (!sorted || mp.positions.length !== 6 * mp.count || mp.motion.length !== mp.count || mp.kind.length !== mp.count)
    mp.count = 0;
  return mp;
}

// Number of machine-path segments to draw at time t (those with t0 <= t).
export function machinePathsUntil(mp, t) {
  if (!mp || mp.count === 0) return 0;
  let lo = 0;
  let hi = mp.count;
  while (lo < hi) {
    const mid = (lo + hi) >> 1;
    if (mp.t0[mid] <= t + 1e-9) lo = mid + 1;
    else hi = mid;
  }
  return lo;
}

export function createTimeline(result) {
  const t0 = arrayOf(result, "timeline/t0", Float64Array);
  const tl = {
    t0,
    t1: arrayOf(result, "timeline/t1", Float64Array),
    from: arrayOf(result, "timeline/from"),
    to: arrayOf(result, "timeline/to"),
    motion: arrayOf(result, "timeline/motion", Int32Array),
    tool: arrayOf(result, "timeline/tool", Int32Array),
    kind: arrayOf(result, "timeline/kind", Uint8Array),
    count: t0.length,
  };
  const ok =
    tl.t1.length === tl.count && tl.from.length === 3 * tl.count && tl.to.length === 3 * tl.count &&
    tl.motion.length === tl.count && tl.tool.length === tl.count && tl.kind.length === tl.count;
  if (!ok) tl.count = 0;
  return tl;
}

// Joint values [X, Y, Z], tool in the spindle, segment index and kind at time t. Before the first
// segment: its start (machine home at program start); after the last: its end.
export function sampleTimeline(tl, t) {
  if (!tl || tl.count === 0) return { joints: [0, 0, 0], tool: 0, segment: -1, kind: -1, motion: -1 };
  let lo = 0;
  let hi = tl.count - 1;
  if (t < tl.t0[0]) {
    return { joints: Array.from(tl.from.subarray(0, 3)), tool: 0, segment: -1, kind: -1, motion: -1 };
  }
  while (lo < hi) {
    const mid = (lo + hi + 1) >> 1;
    if (tl.t0[mid] <= t) lo = mid;
    else hi = mid - 1;
  }
  const s = lo;
  const a = tl.t0[s];
  const b = tl.t1[s];
  const f = t >= b ? 1 : b > a ? Math.max(0, (t - a) / (b - a)) : 1;
  const joints = [0, 1, 2].map((k) => tl.from[3 * s + k] + (tl.to[3 * s + k] - tl.from[3 * s + k]) * f);
  return { joints, tool: tl.tool[s], segment: s, kind: tl.kind[s], motion: tl.motion[s] };
}

// Translation of every link (Map name -> [x, y, z]) at joint values {X, Y, Z, ...} by address.
// Rotary joints are not drawn yet (the engine marks such machines machine.drawn = false).
export function linkOffsets(links, joints) {
  const byName = new Map((links || []).map((l) => [l.name, l]));
  const out = new Map();
  const visit = (name, depth) => {
    if (out.has(name)) return out.get(name);
    const l = byName.get(name);
    if (!l || depth > 64) return [0, 0, 0];
    const base = l.parent ? visit(l.parent, depth + 1) : [0, 0, 0];
    let off = base;
    if (l.type === "linear" && l.address && Number.isFinite(joints[l.address])) {
      const q = joints[l.address];
      off = [base[0] + l.axis[0] * q, base[1] + l.axis[1] * q, base[2] + l.axis[2] * q];
    }
    out.set(name, off);
    return off;
  };
  for (const l of links || []) visit(l.name, 0);
  return out;
}

// Joint values array [X, Y, Z] -> {X, Y, Z}.
export function jointMap(joints) {
  return { X: joints[0], Y: joints[1], Z: joints[2] };
}

// First time >= t at which a segment of `kind` starts, or null.
export function nextOfKind(tl, t, kind) {
  for (let s = 0; s < tl.count; ++s) if (tl.kind[s] === kind && tl.t0[s] > t + 1e-9) return tl.t0[s];
  return null;
}
