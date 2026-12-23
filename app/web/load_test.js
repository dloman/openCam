// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
//
// Synthetic load-test program for hsim (task A4): zig-zag facing of the vise_basic job's stock
// (fixtures/hsim/jobs/vise_basic.job.json, 100 x 60 x 20 at G54) with T1 in short G01 segments,
// layer after layer, like dense CAM output. Used by the Examples menu ("load test") to measure a
// large program on the shop PC, and by tools/wasm/hsim_bench.js. TEST DATA ONLY: never proof that
// any program is safe on a machine. Pure function, no DOM.

// Returns {text, motions}: a program with at least `minMotions` interpreted motions.
export function largeProgram(minMotions, { step = 1.0, stepOver = 0.5, depthPerLayer = 0.25 } = {}) {
  const lines = ["%", "O9001 (HSIM LOAD TEST - SYNTHETIC ZIG-ZAG FACING)", "(TEST DATA ONLY - NOT A REAL PROGRAM)",
    "G90 G17 G40 G49 G80 G21", "T1 M06", "G00 G90 G54 X0. Y0. S8000 M03", "G43 H01 Z25. M08", "Z2."];
  let motions = 3; // XY rapid, Z25, Z2
  const f = (v) => {
    const s = v.toFixed(3).replace(/0+$/, "");
    return s.endsWith(".") ? s : s.includes(".") ? s : s + ".";
  };
  let layer = 0;
  while (motions < minMotions) {
    layer += 1;
    // Layers go down to 4 mm, then repeat (air cuts), so any size stays inside the stock.
    const z = -depthPerLayer * (((layer - 1) % 16) + 1);
    lines.push(`G01 Z${f(z)} F300.`);
    motions += 1;
    let forward = true;
    lines.push("F1500.");
    for (let y = 0; y <= 60 + 1e-9 && motions < minMotions; y += stepOver) {
      if (y > 0) {
        lines.push(`Y${f(y)}`);
        motions += 1;
      }
      for (let k = 1; k <= Math.round(100 / step); ++k) {
        const x = forward ? k * step : 100 - k * step;
        lines.push(`X${f(x)}`);
        motions += 1;
      }
      forward = !forward;
    }
    lines.push("G00 Z2.");
    lines.push("X0. Y0.");
    motions += 2;
  }
  lines.push("G00 Z25.", "M09", "G28 G91 Z0.", "G90", "M30", "%");
  motions += 2;
  return { text: lines.join("\n") + "\n", motions };
}
