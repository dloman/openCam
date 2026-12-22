// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
//
// Renderer interface for the hsim viewer. The UI talks only to this interface; the three.js
// implementation lives in app/adapters/three (served as ./adapters/three/three_renderer.js) and
// is the only code that imports three.js.
//
// Frames: the machine view uses the HOME MACHINE FRAME (mm, Z up). Every mesh is given in the
// home frame of the link that carries it; setPose() translates each link. Toolpath, stock,
// fixtures and issue markers ride on the workpiece link. Without a machine (machine: null) the
// view is the program's work coordinates and the tool is drawn as a plain cylinder.
//
// interface Renderer {
//   // Replaces the scene.
//   //   stock: {min, max} box in the path frame, used when there are no stock meshes;
//   //   path: output of path_model.buildPath();
//   //   machine: null, or {links: [{name, parent}], workpieceLink, spindleLink,
//   //     bodies: [{name, kind: "machine"|"spindle"|"fixture", subKind, link, positions, indices}],
//   //     tools: Map<number, [{part: "flutes"|"shank"|"holder", positions, indices}]>,
//   //     stocks: [{positions, indices}]}   (stock snapshots, workpiece link)
//   //   machinePaths: null, or machine_model.createMachinePaths() output: V4's swept paths the
//   //     backplot does not show (G28, G53, M06 moves) and the alternates (dog-leg, Z first),
//   //     tool-tip segments in the path frame, drawn faintly.
//   setScene({ stock, path, machine, machinePaths }): void;
//   // Machine pose: link translations (Map name -> [x, y, z]), tool number in the spindle
//   // (0: none), index into machine.stocks to show.
//   setPose({ linkOffsets, tool, stockIndex }): void;
//   // Toolpath progress: the first `segments` path segments, an optional partial segment
//   // {from, to}, (no machine) the tool tip `tool` with `toolDiameter`, and the first
//   // `machinePathCount` machine-path segments.
//   setProgress({ segments, partial, tool, toolDiameter, machinePathCount }): void;
//   // Issue markers in the path frame: [{ position: [x,y,z], severity: "error"|"cannot_verify"|
//   // "warning", nearMiss: bool, selected: bool }]. Red contacts, amber near misses. `position` is
//   // V4's contact point on the body hit when the engine gives one (positionKind "contact").
//   setIssueMarkers(markers): void;
//   // Bodies tinted as involved in the selected issue (names as in the engine: "holder",
//   // "flutes", "shank", fixture and machine body names, "stock").
//   setHighlight(names): void;
//   // {machine, path, stock, fixtures, tool}: booleans.
//   setVisibility(flags): void;
//   frameAll(): void;        // fit the camera to the work area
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
