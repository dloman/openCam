/* SPDX-License-Identifier: AGPL-3.0-or-later
 * Copyright (C) 2026 The cam contributors */
/* hsim C API: the boundary between the browser simulator (app/web, through WebAssembly) and the
 * engine's NC program check: V7 setup files and pre-run checks, V1/V6 interpreter, V2 height-map
 * stock, V3 posted-program check.
 *
 * Separate from app/core_api/cam_core.h on purpose: cam_core.h is the project/operation API of the
 * main application and is frozen at version 1. hsim needs a stateless "check this NC file against
 * this setup" call that has no project, so it gets its own small, versioned header. When the
 * simulator calls are folded into cam_core.h (A4 scope, through the core_api versioning rules),
 * this header becomes a thin compatibility shim.
 *
 * Version 2 (this header): inputs are the V7 files of docs/formats/hsim-setup.md (machine file
 * "hsim.machine/1" and job file "hsim.job/1"), the main program, and the subprogram files the
 * job lists. Version 1 (one provisional "setup JSON") is retired.
 *
 * Contract
 *   - All strings are UTF-8, NUL-terminated.
 *   - hsim_run() never returns NULL. The returned JSON is owned by the library and valid until the
 *     next hsim_run() or hsim_release() call. Not thread safe: one caller (the Web Worker) at a
 *     time.
 *   - Fail closed. "status" is "verified" only when the pre-run checks (V7 prerunCheck) report
 *     nothing, every motion of the program was modelled, and no issue was found. Any pre-run issue
 *     (error or cannot verify, including every placeholder in the machine file), anything the
 *     engine does not understand (unknown code, malformed file, missing subprogram file, STL body,
 *     unestablished position, other work offset, internal error) gives "cannot verify", never a
 *     silent pass.
 *   - Deterministic: the same inputs give byte-identical output.
 *
 * Subprogram files: subprogram_names[i] is the file name the user opened (a path is allowed; only
 * its last component is used) and subprogram_texts[i] its text. Each job entry {"number", "path"}
 * is matched to the one loaded file whose name equals the last component of "path" (exact, case
 * sensitive). A job entry without a file, or matched by two files, gives "cannot verify"; a loaded
 * file the job does not list is not used and gives a warning. The arrays may be NULL when
 * subprogram_count is 0.
 *
 * STL machine bodies are not loaded in version 2 (no STL reader yet): a machine file with an "stl"
 * body gives "cannot verify".
 *
 * Result JSON (version 2):
 *   {
 *     "apiVersion": 2,
 *     "status": "verified" | "issues found" | "cannot verify",
 *     "summary": "...",
 *     "programNumber": "1001",
 *     "programs": ["", "O1000", ...],      // "" = the main program; motion field "program"
 *                                           // indexes this list
 *     "motionCount": N, "simulatedMotions": M,
 *     "motionFields": ["kind","line","tool","feed","x0","y0","z0","x1","y1","z1",
 *                      "cx","cy","cz","plane","ccw","cycle","program"],
 *     "motions": [[...17 numbers or null...], ...],  // kind 0 rapid, 1 feed, 2 arc, 3 home;
 *                                                    // plane 0 XY, 1 XZ, 2 YZ; null = unknown;
 *                                                    // coordinates in the job's setup_wcs
 *     "issues": [{"stage": "input" | "prerun" | "simulation",
 *                 "kind": "...",                     // prerun kinds are V7 issueKindName()
 *                 "severity": "error" | "cannot_verify" | "warning",
 *                 "program": "",                     // "" main program or setup, "O1000", ...
 *                 "line": 6,                         // 0 = not tied to a line
 *                 "message": "..."}],                // sorted by stage, program, line, kind
 *     "assumptions": ["..."],
 *     "setup": {                                     // present when both files were read
 *       "machineId": "...", "machineName": "...", "jobDescription": "...",
 *       "setupWcs": "G54", "workOffset": [x, y, z],
 *       "placeholders": [{"field": "...", "note": "..."}],   // non-empty: placeholder machine
 *       "fixtures": [{"name": "...", "kind": "vise_jaw", "shape": "box", "min": [...], "max": [...]}]
 *     },
 *     "stock": {"min": [...], "max": [...]}          // in setup_wcs coordinates
 *   }
 */
#ifndef CAM_HSIM_API_H_
#define CAM_HSIM_API_H_

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define HSIM_API_VERSION 2

int32_t hsim_api_version(void);

/* Checks `program` (NC text as the control reads it) against the machine and job files, with the
 * subprogram files the job lists. Returns result JSON. */
const char* hsim_run(const char* machine_json, const char* job_json, const char* program,
                     int32_t subprogram_count, const char* const* subprogram_names,
                     const char* const* subprogram_texts);

/* Frees the last result early (optional). */
void hsim_release(void);

#ifdef __cplusplus
}
#endif

#endif /* CAM_HSIM_API_H_ */
