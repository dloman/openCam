// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
// FakeCore: canned implementation of the core C API (app/core_api/cam_core.h) so the Flutter
// shell (M2-6) and viewer integration can be built before the real core (M2-5).
// One setup, one operation ("op-contour"), whose toolpath is the fixture rectangle contour.
#include <cstring>
#include <new>
#include <sstream>
#include <string>

#include "app/core_api/cam_core.h"
#include "engine/fixtures/fixtures.h"

struct cam_core {
  std::string lastError;
  std::string scratch;     // backing store for returned strings
  bool projectOpen = false;
  bool generated = false;
};

namespace {
const char* kTypes[] = {"rapid", "cutting", "lead_in", "lead_out", "ramp", "plunge", "link", "retract"};

void appendVec(std::ostringstream& os, cam::Vec3 v) { os << "[" << v.x << "," << v.y << "," << v.z << "]"; }

cam_status fail(cam_core* c, cam_status s, const char* msg) {
  c->lastError = msg;
  return s;
}
}  // namespace

extern "C" {

int32_t cam_api_version(void) { return CAM_CORE_API_VERSION; }

cam_status cam_core_create(cam_core** out) {
  if (!out) return CAM_ERR_INVALID_ARGUMENT;
  *out = new (std::nothrow) cam_core();
  return *out ? CAM_OK : CAM_ERR_INTERNAL;
}

void cam_core_destroy(cam_core* core) { delete core; }

const char* cam_last_error(const cam_core* core) { return core ? core->lastError.c_str() : "null core"; }

cam_status cam_project_open(cam_core* core, const char* path) {
  if (!core || !path) return CAM_ERR_INVALID_ARGUMENT;
  core->projectOpen = true;  // fake: any path opens the canned project
  return CAM_OK;
}

cam_status cam_project_new(cam_core* core) {
  if (!core) return CAM_ERR_INVALID_ARGUMENT;
  core->projectOpen = true;
  return CAM_OK;
}

cam_status cam_project_tree_json(cam_core* core, const char** out_json) {
  if (!core || !out_json) return CAM_ERR_INVALID_ARGUMENT;
  if (!core->projectOpen) return fail(core, CAM_ERR_NOT_FOUND, "no project open");
  core->scratch = std::string("{\"setups\":[{\"id\":\"setup-1\",\"name\":\"Setup 1\",\"operations\":[") +
                  "{\"id\":\"op-contour\",\"name\":\"Contour\",\"type\":\"fake_contour\",\"state\":\"" +
                  (core->generated ? "valid" : "dirty") + "\"}]}]}";
  *out_json = core->scratch.c_str();
  return CAM_OK;
}

cam_status cam_generate(cam_core* core, const char* operation_id, uint64_t* out_job) {
  if (!core || !operation_id || !out_job) return CAM_ERR_INVALID_ARGUMENT;
  if (std::strcmp(operation_id, "op-contour") != 0) return fail(core, CAM_ERR_NOT_FOUND, "unknown operation");
  core->generated = true;  // fake: completes instantly
  *out_job = 1;
  return CAM_OK;
}

cam_status cam_job_state_get(cam_core* core, uint64_t job, cam_job_state* out_state) {
  if (!core || !out_state) return CAM_ERR_INVALID_ARGUMENT;
  if (job != 1) return fail(core, CAM_ERR_NOT_FOUND, "unknown job");
  *out_state = CAM_JOB_DONE;
  return CAM_OK;
}

cam_status cam_job_cancel(cam_core* core, uint64_t job) {
  if (!core) return CAM_ERR_INVALID_ARGUMENT;
  return job == 1 ? CAM_OK : fail(core, CAM_ERR_NOT_FOUND, "unknown job");
}

cam_status cam_toolpath_json(cam_core* core, const char* operation_id, const char** out_json) {
  if (!core || !operation_id || !out_json) return CAM_ERR_INVALID_ARGUMENT;
  if (std::strcmp(operation_id, "op-contour") != 0) return fail(core, CAM_ERR_NOT_FOUND, "unknown operation");
  if (!core->generated) return fail(core, CAM_ERR_NOT_FOUND, "operation not generated");
  const cam::Toolpath tp = cam::fixtures::rectangleContourToolpath();
  std::ostringstream os;
  os << "{\"start\":";
  appendVec(os, tp.start);
  os << ",\"moves\":[";
  for (std::size_t i = 0; i < tp.moves.size(); ++i) {
    if (i) os << ",";
    if (const auto* l = std::get_if<cam::LinearMove>(&tp.moves[i])) {
      os << "{\"kind\":\"linear\",\"to\":";
      appendVec(os, l->to);
      os << ",\"feed\":" << l->feed << ",\"type\":\"" << kTypes[static_cast<int>(l->type)] << "\"}";
    } else {
      const auto& a = std::get<cam::ArcMove>(tp.moves[i]);
      os << "{\"kind\":\"arc\",\"to\":";
      appendVec(os, a.to);
      os << ",\"center\":";
      appendVec(os, a.center);
      os << ",\"ccw\":" << (a.ccw ? "true" : "false") << ",\"feed\":" << a.feed << ",\"type\":\""
         << kTypes[static_cast<int>(a.type)] << "\"}";
    }
  }
  os << "]}";
  core->scratch = os.str();
  *out_json = core->scratch.c_str();
  return CAM_OK;
}

cam_status cam_post_program(cam_core* core, const char* setup_id, const char** out_program) {
  if (!core || !setup_id || !out_program) return CAM_ERR_INVALID_ARGUMENT;
  core->scratch = "%\nO1001 (FAKE CORE PROGRAM - NOT FOR MACHINING)\nM30\n%\n";
  *out_program = core->scratch.c_str();
  return CAM_OK;
}

}  // extern "C"
