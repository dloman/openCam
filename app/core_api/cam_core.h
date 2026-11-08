/* SPDX-License-Identifier: AGPL-3.0-or-later
 * Copyright (C) 2026 The cam contributors */
/* Application core C API: the only boundary between UI shells (Flutter via dart:ffi,
 * a web shell, tests) and the C++ core. Stable C ABI; versioned.
 *
 * Contract
 *   - All strings are UTF-8, NUL-terminated. Strings returned by the core are owned by the core
 *     and valid until the next call on the same handle, unless documented otherwise.
 *   - Data payloads (project tree, toolpaths) are returned as JSON text in API version 1; a
 *     binary channel for large toolpaths and meshes comes with the viewport integration (M2).
 *   - Functions never throw across the boundary; they return a cam_status code, and
 *     cam_last_error() describes the most recent failure on that handle.
 *   - Thread safety: one handle per thread, or external synchronization. Long work runs in the
 *     core's own workers; cam_generate() only queues it.
 */
#ifndef CAM_CORE_API_H_
#define CAM_CORE_API_H_

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define CAM_CORE_API_VERSION 1

typedef struct cam_core cam_core; /* opaque */

typedef enum cam_status {
  CAM_OK = 0,
  CAM_ERR_INVALID_ARGUMENT = 1,
  CAM_ERR_NOT_FOUND = 2,
  CAM_ERR_UNSUPPORTED = 3,
  CAM_ERR_IO = 4,
  CAM_ERR_BUSY = 5,
  CAM_ERR_INTERNAL = 6
} cam_status;

typedef enum cam_job_state {
  CAM_JOB_QUEUED = 0,
  CAM_JOB_RUNNING = 1,
  CAM_JOB_DONE = 2,
  CAM_JOB_FAILED = 3,
  CAM_JOB_CANCELLED = 4
} cam_job_state;

int32_t cam_api_version(void);

cam_status cam_core_create(cam_core** out);
void cam_core_destroy(cam_core* core);

const char* cam_last_error(const cam_core* core);

cam_status cam_project_open(cam_core* core, const char* path);
cam_status cam_project_new(cam_core* core);
/* JSON: {"setups":[{"id":..,"name":..,"operations":[{"id":..,"name":..,"type":..,"state":..}]}]} */
cam_status cam_project_tree_json(cam_core* core, const char** out_json);

cam_status cam_generate(cam_core* core, const char* operation_id, uint64_t* out_job);
cam_status cam_job_state_get(cam_core* core, uint64_t job, cam_job_state* out_state);
cam_status cam_job_cancel(cam_core* core, uint64_t job);

/* JSON: {"start":[x,y,z],"moves":[{"kind":"linear","to":[..],"feed":..,"type":"cutting"},..]} */
cam_status cam_toolpath_json(cam_core* core, const char* operation_id, const char** out_json);

cam_status cam_post_program(cam_core* core, const char* setup_id, const char** out_program);

#ifdef __cplusplus
}
#endif

#endif /* CAM_CORE_API_H_ */
