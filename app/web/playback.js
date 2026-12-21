// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
//
// Playback clock over a path_model path: play/pause at 1x..100x or "max", single block forward
// and back, jump to a line. Pure state plus a requestAnimationFrame driver; no DOM.
import { motionAt } from "./path_model.js";

const kEps = 1e-9;
const kMaxSeconds = 3; // "max" plays the whole program in about this long

// Consecutive motions with the same source line in the same program form one block. `program`
// indexes result.programs (0 = main program; older results without the field count as main).
export function blocksOf(result, path) {
  const motions = (result && result.motions) || [];
  const blocks = [];
  for (let i = 0; i < motions.length; ++i) {
    const line = motions[i][1];
    const program = motions[i][16] ?? 0;
    const last = blocks[blocks.length - 1];
    if (last && last.line === line && last.program === program) {
      last.lastMotion = i;
      last.endTime = path.motionTime[i + 1];
    } else {
      blocks.push({ line, program, firstMotion: i, lastMotion: i, startTime: path.motionTime[i], endTime: path.motionTime[i + 1] });
    }
  }
  return blocks;
}

export function createPlayback({ onFrame }) {
  let path = null;
  let blocks = [];
  let t = 0;
  let total = 0;
  let playing = false;
  let speed = 1; // number or "max"
  let lastWall = 0;
  let raf = 0;
  // Index of the block the single-block controls stand on (-1: program start). Set by the block
  // controls so zero-duration blocks (tool change, G28, moves from unknown positions) are visited
  // one at a time, as single block does on the control; null while the clock drives playback.
  let cursor = -1;

  const emit = () => onFrame({ time: t, total, playing, motion: currentMotion() });

  function currentMotion() {
    if (!path || path.motionCount === 0) return -1;
    if (cursor !== null) return cursor >= 0 ? blocks[cursor].lastMotion : -1;
    if (t <= 0) return -1;
    return Math.max(0, motionAt(path, t - kEps));
  }

  // Block whose end is the latest at or before t (-1 if none).
  function blockAtTime() {
    let c = -1;
    for (let i = 0; i < blocks.length && blocks[i].endTime <= t + kEps; ++i) c = i;
    return c;
  }

  function tick(wall) {
    raf = 0;
    if (!playing) return;
    const dt = Math.min(0.25, (wall - lastWall) / 1000);
    lastWall = wall;
    const rate = speed === "max" ? Math.max(1, total / kMaxSeconds) : speed;
    t = Math.min(total, t + dt * rate);
    cursor = null;
    if (t >= total) playing = false;
    emit();
    if (playing) raf = requestAnimationFrame(tick);
  }

  function seek(time, block = null) {
    t = Math.max(0, Math.min(total, time));
    cursor = block;
    emit();
  }

  return {
    load(result, newPath) {
      path = newPath;
      blocks = blocksOf(result, newPath);
      total = newPath.motionTime[newPath.motionCount] || 0;
      playing = false;
      t = 0;
      cursor = -1;
      emit();
    },
    play() {
      if (!path) return;
      if (t >= total) t = 0;
      playing = true;
      lastWall = performance.now();
      if (!raf) raf = requestAnimationFrame(tick);
      emit();
    },
    pause() {
      playing = false;
      emit();
    },
    toggle() {
      playing ? this.pause() : this.play();
    },
    setSpeed(s) {
      speed = s;
    },
    stepForward() {
      playing = false;
      const c = Math.min(blocks.length - 1, (cursor === null ? blockAtTime() : cursor) + 1);
      if (c >= 0) seek(blocks[c].endTime, c);
    },
    stepBack() {
      playing = false;
      let c = cursor === null ? blockAtTime() : cursor;
      // While playing mid-block the clock is past blockAtTime(): back goes to that block's end.
      if (cursor !== null || (c >= 0 && Math.abs(blocks[c].endTime - t) <= kEps)) c -= 1;
      if (c >= 0) seek(blocks[c].endTime, c);
      else seek(0, -1);
    },
    reset() {
      playing = false;
      seek(0, -1);
    },
    seekEnd() {
      playing = false;
      seek(total, blocks.length - 1);
    },
    // Moves to the end of the first block of `line` in `program` (default: main program), or if
    // that line has no motion, of the first later block of that program. Returns true only for an
    // exact line; false (and no move) if there is no such block.
    jumpToLine(line, program = 0) {
      playing = false;
      let c = blocks.findIndex((x) => x.program === program && x.line === line);
      if (c < 0) c = blocks.findIndex((x) => x.program === program && x.line >= line);
      if (c < 0) return false;
      seek(blocks[c].endTime, c);
      return blocks[c].line === line;
    },
    get time() {
      return t;
    },
  };
}
