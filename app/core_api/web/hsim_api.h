/* SPDX-License-Identifier: AGPL-3.0-or-later
 * Copyright (C) 2026 The cam contributors */
/* hsim C API: the boundary between the browser simulator (app/web, through WebAssembly) and the
 * engine's NC program check (V1 interpreter, V2 height-map stock, V3 posted-program check).
 *
 * Separate from app/core_api/cam_core.h on purpose: cam_core.h is the project/operation API of the
 * main application and is frozen at version 1. hsim needs a stateless "check this NC file against
 * this setup" call that has no project, so it gets its own small, versioned header. When the
 * simulator calls are folded into cam_core.h (A4 scope, through the core_api versioning rules),
 * this header becomes a thin compatibility shim.
 *
 * Contract
 *   - All strings are UTF-8, NUL-terminated.
 *   - hsim_run() never returns NULL and never throws. The returned JSON is owned by the library
 *     and valid until the next hsim_run() or hsim_release() call. Not thread safe: one caller
 *     (the Web Worker) at a time.
 *   - Fail closed. "status" is "verified" only when every motion of the program was modelled and
 *     no issue was found. Anything the engine does not understand (unknown code, malformed setup,
 *     unknown tool, unestablished position, unsupported work offset, internal error) gives
 *     "cannot verify" with the line, never a silent pass.
 *   - Deterministic: the same inputs give byte-identical output.
 *
 * Setup JSON (version 1). Lengths in mm, angles in degrees. Unknown keys are an error.
 *   {
 *     "version": 1,
 *     "wcs": "G54",                        // the only work offset the program may use
 *     "workOffset": [x, y, z],             // machine coordinates of that WCS zero (shown with issues)
 *     "stock": {"min": [x,y,z], "max": [x,y,z]},   // in WCS (program) coordinates
 *     "resolution": 0.5,                   // optional height-map cell size, default 0.5
 *     "tools": [{
 *       "number": 1, "shape": "flat",      // flat | ball | bull | drill | spot_drill | tap | chamfer
 *       "diameter": 10, "cornerRadius": 0, "tipAngle": 118, "fluteLength": 22,
 *       "stickout": 35,                    // tip below the holder nose
 *       "holder": {"diameter": 40, "length": 60}
 *     }]
 *   }
 *
 * Result JSON (version 1):
 *   {
 *     "apiVersion": 1,
 *     "status": "verified" | "issues found" | "cannot verify",
 *     "summary": "...",
 *     "programNumber": "1001",
 *     "motionCount": N, "simulatedMotions": M,
 *     "motionFields": ["kind","line","tool","feed","x0","y0","z0","x1","y1","z1",
 *                      "cx","cy","cz","plane","ccw","cycle"],
 *     "motions": [[...16 numbers or null...], ...],  // kind 0 rapid, 1 feed, 2 arc, 3 home;
 *                                                    // plane 0 XY, 1 XZ, 2 YZ; null = unknown
 *     "issues": [{"kind": "...", "severity": "error" | "cannot_verify" | "warning",
 *                 "line": 6, "message": "...", "wcs": "G54", "workOffset": [x,y,z]}],
 *     "stock": {"min": [...], "max": [...]}
 *   }
 */
#ifndef CAM_HSIM_API_H_
#define CAM_HSIM_API_H_

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define HSIM_API_VERSION 1

int32_t hsim_api_version(void);

/* Checks `program` (NC text as the control reads it) against `setup_json`. Returns result JSON. */
const char* hsim_run(const char* program, const char* setup_json);

/* Frees the last result early (optional). */
void hsim_release(void);

#ifdef __cplusplus
}
#endif

#endif /* CAM_HSIM_API_H_ */
