// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
//
// Renderer interface for the hsim viewer. The UI talks only to this interface; the three.js
// implementation lives in app/adapters/three (served as ./adapters/three/three_renderer.js) and
// is the only code that imports three.js.
//
// Frame: program (WCS) coordinates, mm, Z up.
//
// interface Renderer {
//   // Replaces the scene. stock: {min:[x,y,z], max:[x,y,z]} or null.
//   // path: output of path_model.buildPath() (positions, kinds, bounds).
//   setScene({ stock, path }): void;
//   // Shows the first `segments` path segments, plus an optional partial segment
//   // {from:[..], to:[..]} and the tool tip at `tool` ([x,y,z] or null) with `toolDiameter`.
//   setProgress({ segments, partial, tool, toolDiameter }): void;
//   // Issue markers: [{ position: [x,y,z], severity: "error"|"cannot_verify"|"warning" }].
//   setIssueMarkers(markers): void;
//   frameAll(): void;        // fit the camera to stock and path
//   dispose(): void;
// }
//
// Segment colours by path_model.SegmentKind, shared with the legend in index.html.
export const kSegmentColors = Object.freeze({
  0: "#e5484d", // rapid
  1: "#30a46c", // feed
  2: "#0091ff", // arc feed
  3: "#8e4ec6", // canned-cycle feed
  4: "#f76b15", // canned-cycle rapid
});

export async function loadRenderer(container) {
  const mod = await import("./adapters/three/three_renderer.js");
  return mod.createRenderer(container, kSegmentColors);
}
