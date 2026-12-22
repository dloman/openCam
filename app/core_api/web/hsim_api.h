/* SPDX-License-Identifier: AGPL-3.0-or-later
 * Copyright (C) 2026 The cam contributors */
/* hsim C API: the boundary between the browser simulator (app/web, through WebAssembly) and the
 * engine's NC program check: V7 setup files and pre-run checks, V1/V6 interpreter, V4 machine
 * simulation (contacts through the FCL CollisionWorld, travel, feed, V2 height-map stock).
 *
 * Separate from app/core_api/cam_core.h on purpose: cam_core.h is the project/operation API of the
 * main application and is frozen at version 1. hsim needs a stateless "check this NC file against
 * this setup" call that has no project, so it gets its own small, versioned header.
 *
 * Version 3 (this header). Inputs are unchanged from version 2: the V7 files of
 * docs/formats/hsim-setup.md (machine file "hsim.machine/1", job file "hsim.job/1"), the main
 * program, and the subprogram files the job lists. What changed:
 *   - the check is the V4 machine simulation (engine/sim/machine/machine_sim.h); version 2's V3
 *     stock-box check and its lexical tool-length scan are retired;
 *   - per-motion data and meshes come as a BINARY BLOB of named typed arrays
 *     (hsim_result_data / hsim_result_data_size) described by the JSON member "binary"; the JSON
 *     "motions" array of version 2 is gone.
 *
 * Contract
 *   - All strings are UTF-8, NUL-terminated.
 *   - hsim_run() never returns NULL. The returned JSON and the blob are owned by the library and
 *     valid until the next hsim_run() or hsim_release() call. Not thread safe: one caller (the Web
 *     Worker) at a time.
 *   - Fail closed. "status" is "verified" only when the files were read, the pre-run checks (V7
 *     prerunCheck) report nothing, the interpreter accepted every block without a warning, and the
 *     V4 machine simulation returned "verified" (every motion simulated, no error, nothing it could
 *     not model). Any input or pre-run issue gives "cannot verify"; otherwise V4's verdict is used
 *     ("issues found" when V4 found an error, "cannot verify" when it could not model something).
 *     V4 warnings (near misses) are listed and do not change V4's verdict.
 *   - Display data (machine timeline, meshes, stock snapshots, timestamps) never changes the
 *     verdict; see app/core_api/web/hsim_scene.h for how it is made and its limits.
 *   - Deterministic: the same inputs give byte-identical JSON and blob.
 *
 * Subprogram files: subprogram_names[i] is the file name the user opened (a path is allowed; only
 * its last component is used) and subprogram_texts[i] its text. Each job entry {"number", "path"}
 * is matched to the one loaded file whose name equals the last component of "path" (exact, case
 * sensitive). A job entry without a file, or matched by two files, gives "cannot verify"; a loaded
 * file the job does not list is not used and gives a warning. The arrays may be NULL when
 * subprogram_count is 0.
 *
 * STL machine bodies are not loaded (no STL reader yet): a machine file with an "stl" body gives
 * "cannot verify".
 *
 * Result JSON (version 3). Members may be ADDED in later minor revisions; readers must ignore
 * members they do not know.
 *   {
 *     "apiVersion": 3,
 *     "status": "verified" | "issues found" | "cannot verify",
 *     "summary": "...",
 *     "engineStatus": "verified" | "issues_found" | "cannot_verify" | "not_run",   // V4's own
 *     "programNumber": "1001",
 *     "programs": ["", "O1000", ...],       // "" = main program; motion/program indexes this list
 *     "motionCount": N, "simulatedMotions": M,
 *     "issues": [{                           // input, then prerun, then simulation (execution order)
 *        "stage": "input" | "prerun" | "simulation",
 *        "kind": "...",                      // prerun: V7 issueKindName(); simulation: V4
 *                                            // issueKindName() ("fixture_contact", "near_miss", ...)
 *                                            // or "interpreter", "interpreter_warning"
 *        "severity": "error" | "cannot_verify" | "warning",
 *        "program": "", "line": 6,           // line 0 = not tied to a line
 *        "message": "...",
 *        // V4 issues only:
 *        "motion": 12,                       // interpreted motion index, -1 for setup issues
 *        "bodies": ["holder", "fixed jaw"], "roles": ["holder", "fixture"], "distance": 0,
 *        "axes": {"X": -340.2, "Y": ..., "Z": ...},   // machine joint values at the event (null:
 *                                                     // unknown)
 *        "axis": "Z", "value": ..., "limit": ...,      // over-travel / feed
 *        "tool": 1, "workOffset": "G54", "workOffsetValue": [x,y,z],
 *        "lengthOffset": 1, "lengthOffsetValue": 95, "stockSnapshot": "...",
 *        // every issue (display; null when not placed):
 *        "time": 12.5,                       // playback time of the event, seconds
 *        "position": [x,y,z],                // tool tip at the event, workpiece-link home frame
 *        "positionWcs": [x,y,z]}],           // the same point in setup work coordinates
 *     "assumptions": ["..."],                // V4's assumptions for this run
 *     "stockChecks": [{index, throughMotion, reason, volume}],   // V4's stock meshes
 *     "toolChangeMoves": K,
 *     "setup": {machineId, machineName, jobDescription, setupWcs, workOffset, placeholders,
 *               fixtures, lengthOffsets},
 *     "stock": {"min": [...], "max": [...]},  // setup work coordinates
 *     // Display (hsim_scene.h), present when the interpreter ran:
 *     "machine": {"drawn": bool, "links": [{name, parent, address, type, axis, min, max, rapidRate,
 *                 maxFeed}], "spindle": {link, gaugePoint, toolDirection}, "workpieceLink",
 *                 "toolChangePosition", "setupOrigin", "workOffsets": [{code, value, partZero}]},
 *     "bodies": [{name, kind: "machine"|"spindle"|"fixture", subKind, link, mesh}],
 *     "tools": [{number, description, lengthOffset, diameter, fluteLength, stickOut, gaugeLength,
 *                parts: [{part: "flutes"|"shank"|"holder", mesh}]}],
 *     "toolChanges": [{time, nextMotion, tool, previousTool, program, line}],
 *     "timing": {model, totalSeconds, toolChangeSeconds, toolChangeSecondsIsPlaceholder,
 *                fallbackRapid},
 *     "stockResolution": 0.5,
 *     "stockSnapshots": [{throughMotion, time, reason, link, mesh}],
 *     "displayNotes": ["..."],
 *     "binary": {"byteLength": B, "arrays": [{"name", "type": "u8"|"i32"|"u32"|"f32"|"f64",
 *                "offset", "length"}]}      // offsets in bytes (8-aligned), length in elements
 *   }
 *
 * Arrays in the blob (n = motionCount, m = timeline segments; "x3" = 3 per element):
 *   motion/kind u8 (0 rapid, 1 feed, 2 arc, 3 G28 home), motion/flags u8 (1 ccw, 2 canned cycle,
 *   4 cutter comp, 8 spindle on), motion/plane u8 (0 XY, 1 XZ, 2 YZ), motion/line i32,
 *   motion/program i32 (-1 unknown), motion/tool i32, motion/wcs i32 (index into
 *   machine.workOffsets), motion/feed f32 (mm/min), motion/rpm f32, motion/from f32x3,
 *   motion/to f32x3, motion/center f32x3 (work coordinates; NaN = unknown / not an arc),
 *   motion/t0 f64, motion/t1 f64 (seconds);
 *   timeline/t0 f64, timeline/t1 f64, timeline/from f32x3, timeline/to f32x3 (machine joint
 *   values X, Y, Z), timeline/motion i32 (-1: M06 move), timeline/tool i32, timeline/kind u8
 *   (0 rapid, 1 feed, 2 arc chord, 3 home, 4 M06 move, 5 tool swap);
 *   <mesh>/positions f32x3 and <mesh>/indices u32 for every "mesh" named above (frames in
 *   hsim_scene.h).
 */
#ifndef CAM_HSIM_API_H_
#define CAM_HSIM_API_H_

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define HSIM_API_VERSION 3

int32_t hsim_api_version(void);

/* Checks `program` (NC text as the control reads it) against the machine and job files, with the
 * subprogram files the job lists. Returns result JSON. */
const char* hsim_run(const char* machine_json, const char* job_json, const char* program,
                     int32_t subprogram_count, const char* const* subprogram_names,
                     const char* const* subprogram_texts);

/* The binary blob of the last result (NULL and 0 when empty). */
const uint8_t* hsim_result_data(void);
uint32_t hsim_result_data_size(void);

/* Frees the last result early (optional). */
void hsim_release(void);

#ifdef __cplusplus
}
#endif

#endif /* CAM_HSIM_API_H_ */
