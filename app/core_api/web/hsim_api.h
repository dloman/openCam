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
 * Version 3 (this header). Inputs: the V7 files of docs/formats/hsim-setup.md (machine file
 * "hsim.machine/3", job file "hsim.job/3"), the main program, and the subprogram files the job
 * lists. What changed from version 2:
 *   - the check is the V4 machine simulation (engine/sim/machine/machine_sim.h); version 2's V3
 *     stock-box check and its lexical tool-length scan are retired;
 *   - per-motion data and meshes come as a BINARY BLOB of named typed arrays
 *     (hsim_result_data / hsim_result_data_size) described by the JSON member "binary"; the JSON
 *     "motions" array of version 2 is gone.
 *
 * Revision 1 of version 3 (HSIM_API_REVISION, additive; readers of revision 0 keep working):
 *   - the V8 cycle-time estimate: JSON "cycleTime", and the playback times (motion/t0, motion/t1,
 *     timeline, tool changes, issue times) are the estimate's;
 *   - hsim_retime(): the estimate again with operator overrides, without simulating again;
 *   - interpreter notes (codes accepted on purpose without being modelled, e.g. G187 P1) are
 *     issues with severity "info" and kind "interpreter_note"; they never change "status";
 *   - "setup" carries the setup-panel data (units, tool length reference, placeholders of both
 *     files, offsets, tool table);
 *   - hsim_set_progress(): phase progress during hsim_run (for a long program's progress bar).
 *
 * Revision 2 of version 3 (additive):
 *   - the machine timeline is V4's own swept paths (MachineSimResult::sweptPaths), no longer a
 *     replay of V4's rules in the app; timeline kind 6 = G53 move; ghost paths ("machinePath/..."
 *     dog-leg and G28 Z-first alternates, and the G28 / G53 / M06 moves the backplot cannot show);
 *   - issues with a V4 contact point are placed AT the contact: "position" is the closest point on
 *     the body that was hit ("positionKind": "contact"; "tool_tip" otherwise), "movingPosition"
 *     the moving body's closest point, and "contact" carries V4's points in the machine frame and
 *     in the motion's work coordinates;
 *   - "offsetChanges" (G10 / G52 / G92) and per-motion G53 machine targets, G43 H and local shift
 *     for the program view and the readout;
 *   - the cycle time reads the machine file's "timing" (values listed as placeholders stay stubs)
 *     and lists Settings 10 / 44 / 85 as stubs (no keys in the machine file); events come from the
 *     interpreter, including G84/G74 spindle reversals and G82/G89 hole-bottom dwells;
 *   - part zero includes the table-setter top Z (S) like V4, so stock, fixtures and path sit where
 *     V4 checked them for "table_setter" jobs.
 *
 * Revision 3 of version 3 (additive):
 *   - hsim_validate_setup(): reads a machine file and a job file with the engine's strict readers
 *     only (no program, no checks, no simulation), for the browser's setup editor: the reader's
 *     error (which names the field path) for each file, and the "setup" object when both read.
 *
 * Revision 4 of version 3 (additive):
 *   - block delete "either" (machine file controller_profile.block_delete, docs/formats/
 *     hsim-setup.md): the operator may run the switch on or off, so the program is checked with
 *     the switch ON and with it OFF when any text that runs has a block-delete line ("/"), and
 *     once when none has (both positions run the same blocks). "status" is the worst of the runs:
 *     "verified" only if every run verifies. Issues carry "blockDelete": "on" | "off" | "both"
 *     (an issue of the second run equal to one of the first, by stage, kind, severity, program,
 *     line and message, is listed once as "both"; input issues are "both"). A fixed switch
 *     (true / false) is one run and its issues have no "blockDelete" member;
 *   - "blockDelete": {setting: "on" | "off" | "either", blockDeleteLines: n, shown: position,
 *     runs: [{position: "on" | "off" | "both", status, motionCount, simulatedMotions,
 *     cycleSeconds (V8 estimate at 100 %, null when not available), shown}]}, runs in the order
 *     ON, OFF;
 *   - the playback, scene, blob, "cycleTime", "motionCount", "engineStatus", "stockChecks",
 *     hsim_retime and the issue places ("time", "position", ...) are those of ONE run, the shown
 *     one: the switch OFF run by default (every block of the file runs, so the playback holds
 *     every line), the ON run after hsim_set_block_delete_shown(1). An issue found only in the
 *     run not shown has "time", "position" and "positionWcs" null; its "motion" and "contact"
 *     are that run's;
 *   - "assumptions" start with hsim's block delete statement; V4's of a run not shown follow the
 *     shown run's when they differ;
 *   - hsim_set_block_delete_shown().
 *
 * Contract
 *   - All strings are UTF-8, NUL-terminated.
 *   - hsim_run() never returns NULL. The returned JSON and the blob are owned by the library and
 *     valid until the next hsim_run() or hsim_release() call. Not thread safe: one caller (the Web
 *     Worker) at a time.
 *   - Fail closed. "status" is "verified" only when the files were read, the pre-run checks (V7
 *     prerunCheck) report nothing, the interpreter accepted every block without a warning (notes,
 *     severity "info", are not warnings and are ignored by this rule), and the
 *     V4 machine simulation returned "verified" (every motion simulated, no error, nothing it could
 *     not model; a program with no motion is "cannot verify"). Any input or pre-run issue (a pre-run warning such as reference_tool_in_spindle
 *     included) gives "cannot verify"; otherwise V4's verdict is used ("issues found" when V4
 *     found an error, "cannot verify" when it could not model something).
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
 * Setup file versions (RFC 0011 card C5; the result format is unchanged, so the revision stays 4):
 * machine and job files may be version 3 or 4. A version 4 machine file names its controller
 * profile by path; the browser cannot read files next to it, so the profile used is the one
 * shipped with hsim (controllers/<name>.controller.json, app/core_api/web/shipped_profiles.h) whose
 * file name equals the path's last component. No such profile, or one that does not load or does
 * not accept the file's controller_settings, gives a pre-run issue "controller_profile" (cannot
 * verify). The rotary keys of a version 4 machine file reach the interpreter; the browser does not
 * pass them to the machine simulation yet, so rotary motions are "cannot verify" there.
 *
 * Result JSON (version 3). Members may be ADDED in later minor revisions; readers must ignore
 * members they do not know.
 *   {
 *     "apiVersion": 3,
 *     "apiRevision": 1,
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
 *                                            // or "interpreter", "interpreter_warning",
 *                                            // "interpreter_note"
 *        "severity": "error" | "cannot_verify" | "warning" | "info",   // info: interpreter notes
 *                                            // only; never affects "status"
 *        "program": "", "line": 6,           // line 0 = not tied to a line
 *        "message": "...",
 *        "blockDelete": "on" | "off" | "both",   // rev. 4, block delete "either" only
 *        // V4 issues only:
 *        "motion": 12,                       // interpreted motion index, -1 for setup issues
 *        "bodies": ["holder", "fixed jaw"], "roles": ["holder", "fixture"], "distance": 0,
 *        "axes": {"X": -340.2, "Y": ..., "Z": ...},   // machine joint values at the event (null:
 *                                                     // unknown)
 *        "axis": "Z", "value": ..., "limit": ...,      // over-travel / feed
 *        "tool": 1, "workOffset": "G54", "workOffsetValue": [x,y,z],
 *        "lengthOffset": 1, "lengthOffsetValue": 95, "stockSnapshot": "...",
 *        "contact": null | {machine, work, movingMachine, movingWork},   // rev. 2: V4's contact
 *                                            // point on the body hit and on the moving body,
 *                                            // machine frame / the motion's work coordinates
 *        // every issue (display; null when not placed):
 *        "time": 12.5,                       // playback time of the event, seconds
 *        "position": [x,y,z],                // rev. 2: the contact point when V4 gives one, else
 *                                            // the tool tip at the event; workpiece-link home frame
 *        "positionWcs": [x,y,z],             // the same point in setup work coordinates
 *        "positionKind": "contact" | "tool_tip",   // rev. 2, when "position" is set
 *        "movingPosition": [x,y,z]}],        // rev. 2, contacts: the moving body's closest point
 *     "assumptions": ["..."],                // V4's assumptions for this run
 *     "stockChecks": [{index, throughMotion, reason, volume}],   // V4's stock meshes
 *     "toolChangeMoves": K,
 *     "setup": {machineId, machineName, jobDescription, setupWcs, workOffset,
 *               placeholders (machine file's; same as machinePlaceholders), fixtures,
 *               lengthOffsets ({"1": total}),
 *               controlUnits: "mm" | "inch" (Setting 9 of the machine profile),
 *               lengthReference: {kind: "tool_length" | "table_setter" | "reference_tool",
 *                                 setterTopZ (table_setter), referenceTool and
 *                                 referenceGaugeLength (reference_tool), offset (S)},
 *               lengthCheckTolerance, machinePlaceholders: [{field, note}],
 *               jobPlaceholders: [{field, note}], workOffsets: [{code, value}],
 *               lengthRegisters / diameterRegisters: {"1": {geometry, wear, total}},
 *               toolTable: [{number, description, hRegister, hFrom: "tool" | "number", hTotal,
 *                            dRegister, dTotal, diameter, stickOut, gaugeLength,
 *                            impliedLength (H - S), lengthDifference (H - S - gauge),
 *                            lengthMismatch (|difference| > tolerance; display, the pre-run check
 *                            tool_length_mismatch decides)}]},   // all lengths mm (job files in
 *                                                                // inch are converted at load)
 *     "stock": {"min": [...], "max": [...]},  // setup work coordinates
 *     // Display (hsim_scene.h), present when the interpreter ran:
 *     "machine": {"drawn": bool, "links": [{name, parent, address, type, axis, min, max, rapidRate,
 *                 maxFeed}], "spindle": {link, gaugePoint, toolDirection}, "workpieceLink",
 *                 "toolChangePosition", "setupOrigin", "workOffsets": [{code, value, partZero}]},
 *     "bodies": [{name, kind: "machine"|"spindle"|"fixture", subKind, link, mesh}],
 *     "tools": [{number, description, lengthOffset, diameter, fluteLength, stickOut, gaugeLength,
 *                parts: [{part: "flutes"|"shank"|"holder", mesh}]}],
 *     "toolChanges": [{time, nextMotion, tool, previousTool, program, line}],
 *     "cycleTime": {available, source, events: "interpreter", rapidOverride, feedOverride (1 =
 *                   100 %), totalSeconds, breakdown: {cutting, rapid, toolChange, dwell, other},
 *                   perTool: [{tool, totalSeconds, breakdown}], toolChanges, programStops,
 *                   optionalStops, stubsUsed: [{field, value, unit, note}], notes: [...],
 *                   error (when not available)},   // estimate only (engine/sim/cycle_time)
 *     "timing": {model, v8 (times are the V8 estimate's), totalSeconds, toolChangeSeconds,
 *                toolChangeSecondsIsPlaceholder, fallbackRapid},
 *     "stockResolution": 0.5,
 *     "stockSnapshots": [{throughMotion, time, reason, link, mesh}],
 *     "offsetChanges": [{kind: "work_offset" | "tool_length" | "tool_length_wear" | "diameter" |
 *                        "diameter_wear" | "local_shift" | "g92_shift", program, line, target
 *                        ("G54", "H5", "G52", ...), incremental, xyz (null: not given), value,
 *                        motionIndex (motions before it)}],   // rev. 2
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
 *   rev. 2: motion/flags also 16 G53 machine-coordinate move, 32 G43 active; motion/machineTo
 *   f32x3 (G53 target in machine coordinates, NaN on axes not commanded and on other motions),
 *   motion/localShift f32x3 (G52 + G92 shift), motion/hRegister i32 (-1: no G43);
 *   machinePath/positions f32x6 (segment start and end, tool tip, workpiece-link home frame),
 *   machinePath/t0 f64 (time from which it is drawn; sorted), machinePath/motion i32 (-1: M06
 *   move), machinePath/kind u8 (0 G28 path, 1 G53 path, 2 M06 move, 3 alternate swept path);
 *   timeline/t0 f64, timeline/t1 f64, timeline/from f32x3, timeline/to f32x3 (machine joint
 *   values X, Y, Z), timeline/motion i32 (-1: M06 move), timeline/tool i32, timeline/kind u8
 *   (0 rapid, 1 feed, 2 arc chord, 3 home, 4 M06 move, 5 tool swap, 6 G53 move);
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
#define HSIM_API_REVISION 4

int32_t hsim_api_version(void);
int32_t hsim_api_revision(void);

/* Checks `program` (NC text as the control reads it) against the machine and job files, with the
 * subprogram files the job lists. Returns result JSON. */
const char* hsim_run(const char* machine_json, const char* job_json, const char* program,
                     int32_t subprogram_count, const char* const* subprogram_names,
                     const char* const* subprogram_texts);

/* The binary blob of the last result (NULL and 0 when empty). */
const uint8_t* hsim_result_data(void);
uint32_t hsim_result_data_size(void);

/* Frees the last result early (optional). The motions kept for hsim_retime stay until the next
 * hsim_run() or hsim_forget(). */
void hsim_release(void);

/* Revision 1. The V8 cycle-time estimate of the last hsim_run() again, with operator overrides
 * (rapid 0 < r <= 100 %, feed 0 < f <= 200 %; the Haas offers rapid 5/25/50/100 % and feed
 * 10..200 %), without simulating again. ESTIMATE ONLY: it changes no issue and no status. Returns
 *   {"apiVersion": 3, "apiRevision": 1, "ok": bool, "error" (when not ok), "motionCount": n,
 *    "cycleTime": {... as in hsim_run ...}, "binary": {...}}
 * with blob arrays motion/t0 and motion/t1 (f64, seconds, n each) when ok. The result replaces the
 * last result (hsim_result_data, hsim_release apply). Before any successful hsim_run, or after
 * hsim_forget(), "ok" is false. */
const char* hsim_retime(double rapid_override_percent, double feed_override_percent);

/* Frees the motions kept for hsim_retime. */
void hsim_forget(void);

/* Revision 3. Reads `machine_json` and `job_json` with the V7 readers (engine/sim/setup) and
 * nothing more: no pre-run check, no program, no simulation. For the setup editor, so an edited file
 * can be checked before it is downloaded. NULL counts as an empty (unreadable) file. Returns
 *   {"apiVersion": 3, "apiRevision": 3,
 *    "machine": {"ok": bool, "error" (when not ok: the reader's message, e.g.
 *                "machine: links[1].joint.min: ...")},
 *    "job": {"ok": bool, "error"},
 *    "setup": {... as hsim_run's "setup" ...} or null unless both files read}
 * The string is owned by the library and valid until the next hsim_validate_setup() call; it does
 * not touch hsim_run's result, blob, or the state kept for hsim_retime. Reading is not a check:
 * a file that reads may still hold placeholders, and the run reports them. */
const char* hsim_validate_setup(const char* machine_json, const char* job_json);

/* Revision 4 (RFC 0011 card C5a). Converts a version 3 machine or job file to version 4 with the
 * engine's converter (engine/sim/setup/convert_v3.h, as tools/hsim:convert_v3_to_v4), which proves
 * the conversion before returning it: the /4 machine file means the same controller dialect, the
 * /4 job file reads to the same job. The kind is the file's schema. A machine file names the
 * shipped Haas classic profile as "haas_classic.controller.json" (a path relative to the machine
 * file: keep a copy of controllers/haas_classic.controller.json next to it; the browser uses its
 * shipped copy). Only a caller's explicit request converts: hsim_run and hsim_validate_setup read
 * a version 3 file as it is. NULL counts as an empty file. Returns
 *   {"apiVersion": 3, "apiRevision": 4, "ok": bool, "kind": "machine" | "job" | "",
 *    "converted": bool (false: the file was already version 4, "text" is the input),
 *    "text": the version 4 file (when ok), "error": the reason (when not ok, e.g. a machine file
 *    whose controller is not haas: "machine: hsim.machine/3 means the Haas classic dialect; ...")}
 * The string is owned by the library and valid until the next hsim_convert_setup() call. */
const char* hsim_convert_setup(const char* file_json);

/* Revision 1. Progress during hsim_run(), for the UI only (it changes no result). `fn` is called on
 * the caller's thread as the run moves through its stages:
 *   1 setup files and pre-run checks, 2 interpreter, 3 cycle-time estimate,
 *   4 machine simulation (V4), 5 display data (stock), 6 result written.
 * `fraction` is the progress within the stage in [0, 1], or -1 when the stage cannot tell. Stage 4
 * reports the share of motions V4 has handled (0 at its start, at most about 1000 steps, 1 at its
 * end). `fn` must not call into hsim. NULL turns it off. hsim_run() cannot be interrupted: the
 * browser cancels by terminating the worker, and a cancelled check has no result (the app shows it
 * as cancelled, "cannot verify"). */
typedef void (*hsim_progress_fn)(int32_t stage, double fraction);
void hsim_set_progress(hsim_progress_fn fn);

/* Revision 4. Which block delete run the next hsim_run() shows (playback, scene, cycle time,
 * issue places) when it checks both positions (block delete "either" and a program with "/"
 * lines): 0 the switch OFF run (the default), anything else the switch ON run. Display only: the
 * status and the issue list do not depend on it (only which run's details and places they carry).
 * Ignored when hsim_run checks one position. Stays set until changed. With two runs the progress
 * stages 1-5 are reported for each run in turn. */
void hsim_set_block_delete_shown(int32_t on);

#ifdef __cplusplus
}
#endif

#endif /* CAM_HSIM_API_H_ */
