// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
#include <cstring>
#include <string>

#include "app/core_api/cam_core.h"
#include "engine/testing/cam_test.h"

CAM_TEST(FakeCore, OpenGenerateToolpath) {
  cam_core* core = nullptr;
  CAM_ASSERT(cam_core_create(&core) == CAM_OK);
  CAM_EXPECT(cam_api_version() == CAM_CORE_API_VERSION);
  const char* json = nullptr;
  CAM_EXPECT(cam_project_tree_json(core, &json) == CAM_ERR_NOT_FOUND);
  CAM_EXPECT(cam_project_new(core) == CAM_OK);
  CAM_EXPECT(cam_project_tree_json(core, &json) == CAM_OK);
  CAM_EXPECT(std::string(json).find("\"dirty\"") != std::string::npos);
  uint64_t job = 0;
  CAM_EXPECT(cam_generate(core, "op-contour", &job) == CAM_OK);
  cam_job_state st;
  CAM_EXPECT(cam_job_state_get(core, job, &st) == CAM_OK && st == CAM_JOB_DONE);
  CAM_EXPECT(cam_toolpath_json(core, "op-contour", &json) == CAM_OK);
  CAM_EXPECT(std::string(json).find("\"kind\":\"arc\"") != std::string::npos);
  CAM_EXPECT(cam_generate(core, "nope", &job) == CAM_ERR_NOT_FOUND);
  CAM_EXPECT(std::strlen(cam_last_error(core)) > 0);
  cam_core_destroy(core);
}
