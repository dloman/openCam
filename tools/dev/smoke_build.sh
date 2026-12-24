#!/usr/bin/env bash
# SPDX-License-Identifier: AGPL-3.0-or-later
# Copyright (C) 2026 The cam contributors
# Fallback build for environments without Bazel (for example a restricted sandbox).
# Bazel is the real build (`bazel test //...`); this script mirrors the spine's test targets
# with plain g++/clang++ so the code can be checked anywhere. Keep it in sync with BUILD files
# until Bazel CI is running, then delete it.
set -euo pipefail
cd "$(dirname "$0")/../.."
CXX="${CXX:-g++}"
# Extra flags, e.g. EXTRA_CXXFLAGS="-fsanitize=address,undefined"
read -r -a EXTRA <<< "${EXTRA_CXXFLAGS:-}"
FLAGS=(-std=c++23 -O2 -Wall -Wextra -Werror -I. "${EXTRA[@]}")
OUT=build-smoke
mkdir -p "$OUT"

TYPES=(engine/types/curve2d.cc engine/types/machine.cc engine/types/mesh.cc engine/types/region2d.cc engine/types/result.cc)
TESTING=(engine/testing/cam_test.cc engine/testing/data_file_smoke.cc)  # data_file.cc needs Bazel runfiles
MAIN=(engine/testing/cam_test_main.cc)
CLDATA=(engine/ports/cldata.cc)
FIXTURES=(engine/fixtures/fixtures.cc)
FAKES=(engine/fakes/fake_geometry_kernel.cc engine/fakes/fake_region2d_ops.cc
       engine/fakes/fake_stock_model.cc engine/fakes/fake_post_runtime.cc
       engine/fakes/fake_tool_library.cc engine/fakes/fake_operation.cc
       engine/fakes/fake_collision_world.cc)
CONFORMANCE=(engine/conformance/region2d_ops_conformance.cc
             engine/conformance/geometry_kernel_conformance.cc
             engine/conformance/stock_model_conformance.cc
             engine/conformance/post_runtime_conformance.cc
             engine/conformance/collision_world_conformance.cc)

build() { local name=$1; shift; echo "build $name"; "$CXX" "${FLAGS[@]}" "$@" -o "$OUT/$name"; }

build types_test "${TYPES[@]}" "${TESTING[@]}" "${MAIN[@]}" "${CLDATA[@]}" "${FIXTURES[@]}" engine/types/types_test.cc
build cldata_test "${TYPES[@]}" "${TESTING[@]}" "${MAIN[@]}" "${CLDATA[@]}" "${FIXTURES[@]}" engine/ports/cldata_test.cc
build fakes_test "${TYPES[@]}" "${TESTING[@]}" "${CLDATA[@]}" "${FIXTURES[@]}" "${FAKES[@]}" "${CONFORMANCE[@]}" engine/fakes/fakes_test.cc
CODEC=(engine/cldata/json.cc engine/cldata/jsonl_codec.cc)
INTERP=(engine/sim/interp/cutter_comp.cc engine/sim/interp/gcode_interpreter.cc)
HEIGHTMAP=(engine/stock/heightmap/heightmap_stock.cc)
DEXEL=(engine/stock/dexel/det_math.cc engine/stock/dexel/dexel_grid.cc engine/stock/dexel/dexel_stock.cc
       engine/stock/dexel/tool_body.cc)
DEXEL_FLAGS=(-ffp-contract=off)  # as DEXEL_COPTS in engine/stock/dexel/BUILD.bazel
build jsonl_codec_test "${TYPES[@]}" "${TESTING[@]}" "${MAIN[@]}" "${CLDATA[@]}" "${FIXTURES[@]}" "${CODEC[@]}" engine/cldata/jsonl_codec_test.cc
build gcode_interpreter_test "${TYPES[@]}" "${TESTING[@]}" "${MAIN[@]}" "${CLDATA[@]}" "${FIXTURES[@]}" "${INTERP[@]}" engine/sim/interp/gcode_interpreter_test.cc
build haas_dialect_test "${TYPES[@]}" "${TESTING[@]}" "${MAIN[@]}" "${INTERP[@]}" engine/sim/interp/haas_dialect_test.cc
build interp_rotary_test "${TYPES[@]}" "${TESTING[@]}" "${MAIN[@]}" "${INTERP[@]}" engine/sim/interp/rotary_test.cc
build heightmap_stock_test "${TYPES[@]}" "${TESTING[@]}" "${CLDATA[@]}" "${FIXTURES[@]}" "${HEIGHTMAP[@]}" engine/conformance/stock_model_conformance.cc engine/stock/heightmap/heightmap_stock_test.cc
build dexel_test "${DEXEL_FLAGS[@]}" "${TYPES[@]}" "${TESTING[@]}" "${CLDATA[@]}" "${FIXTURES[@]}" "${DEXEL[@]}" \
  engine/conformance/stock_model_conformance.cc engine/stock/dexel/test_util.cc engine/stock/dexel/dexel_stock_test.cc \
  engine/stock/dexel/tool_body_test.cc engine/stock/dexel/dexel_test_main.cc
build dexel_parity_test "${DEXEL_FLAGS[@]}" "${TYPES[@]}" "${TESTING[@]}" "${MAIN[@]}" "${CLDATA[@]}" "${FIXTURES[@]}" \
  "${DEXEL[@]}" "${HEIGHTMAP[@]}" engine/stock/dexel/dexel_parity_test.cc
build posted_program_check_test "${TYPES[@]}" "${TESTING[@]}" "${MAIN[@]}" "${CLDATA[@]}" "${FIXTURES[@]}" "${INTERP[@]}" "${HEIGHTMAP[@]}" engine/sim/verify/posted_program_check.cc engine/sim/verify/posted_program_check_test.cc
TOOLS=(engine/tools/json_doc.cc engine/tools/tool_library_file.cc engine/tools/importers.cc engine/tools/feeds.cc)
build tools_test "${TYPES[@]}" "${TESTING[@]}" "${MAIN[@]}" "${CLDATA[@]}" "${FIXTURES[@]}" \
  engine/fakes/fake_tool_library.cc "${TOOLS[@]}" engine/tools/json_doc_test.cc engine/tools/tool_library_file_test.cc \
  engine/tools/importers_test.cc engine/tools/feeds_test.cc
# Clipper2 adapter (G1): pinned sources fetched by third_party/clipper2/fetch_sources.sh.
SMOKE_TESTS_EXTRA=()
if C2=$(third_party/clipper2/fetch_sources.sh "$OUT/third_party/clipper2"); then
  build clipper2_region2d_ops_test "${TYPES[@]}" "${TESTING[@]}" engine/conformance/region2d_ops_conformance.cc \
    -isystem "$C2/include" "$C2/src/clipper.engine.cpp" "$C2/src/clipper.offset.cpp" "$C2/src/clipper.rectclip.cpp" \
    engine/adapters/clipper2/clipper2_region2d_ops.cc engine/adapters/clipper2/clipper2_region2d_ops_test.cc
  SMOKE_TESTS_EXTRA+=(clipper2_region2d_ops_test)
else
  echo "SKIP clipper2_region2d_ops_test: Clipper2 sources unavailable (offline?)"
fi
HEIGHTS=(engine/ops/common/heights/heights.cc engine/ops/common/heights/containment.cc)
build heights_test "${TYPES[@]}" "${TESTING[@]}" "${MAIN[@]}" engine/fakes/fake_region2d_ops.cc "${HEIGHTS[@]}" \
  engine/ops/common/heights/heights_test.cc engine/ops/common/heights/containment_test.cc
CAD_IMPORT=(app/cad_import/bundle.cc app/cad_import/face_naming.cc)
build cad_import_test "${TYPES[@]}" "${TESTING[@]}" "${MAIN[@]}" engine/fakes/fake_geometry_kernel.cc \
  engine/tools/json_doc.cc "${CAD_IMPORT[@]}" app/cad_import/cad_import_test.cc
SETUP=(engine/sim/setup/hsim_setup.cc engine/sim/setup/hsim_setup_writer.cc engine/sim/setup/json_text.cc
       engine/sim/setup/prerun_check.cc engine/tools/json_doc.cc engine/tools/tool_library_file.cc)
build setup_test "${TYPES[@]}" "${TESTING[@]}" "${MAIN[@]}" "${INTERP[@]}" "${SETUP[@]}" \
  engine/sim/setup/setup_test_data.cc engine/sim/setup/hsim_setup_test.cc engine/sim/setup/prerun_check_test.cc
# Controller profiles (RFC 0011, card C2).
CONTROLLER=(engine/sim/controller/behaviour_catalogue.cc engine/sim/controller/controller_profile.cc
            engine/sim/controller/dialect.cc engine/tools/json_doc.cc)
build controller_test "${TYPES[@]}" "${TESTING[@]}" "${MAIN[@]}" "${CONTROLLER[@]}" \
  engine/sim/controller/controller_fuzz_test.cc engine/sim/controller/controller_profile_test.cc \
  engine/sim/controller/dialect_test.cc
build haas_profile_coverage_test "${TYPES[@]}" "${TESTING[@]}" "${MAIN[@]}" "${INTERP[@]}" "${CONTROLLER[@]}" \
  engine/sim/controller/haas_profile_coverage_test.cc
# Cycle time (V8).
CYCLE_TIME=(engine/sim/cycle_time/calibration.cc engine/sim/cycle_time/cycle_time.cc engine/sim/cycle_time/program_events.cc)
build cycle_time_test "${TYPES[@]}" "${TESTING[@]}" "${MAIN[@]}" "${INTERP[@]}" "${SETUP[@]}" "${CYCLE_TIME[@]}" \
  engine/sim/cycle_time/cycle_time_test.cc
# Machine simulation (V4): fake CollisionWorld tests only (the FCL tests need Bazel).
MACHINE=(engine/sim/machine/det_trig.cc engine/sim/machine/line_words.cc engine/sim/machine/heightmap_mesh.cc
         engine/sim/machine/height_bound.cc engine/sim/machine/kinematics.cc
         engine/sim/machine/machine_sim.cc engine/sim/machine/result_dump.cc engine/sim/machine/rotary_motion.cc
         engine/sim/machine/rotary_replay.cc engine/sim/machine/rotary_sweep.cc engine/sim/machine/tool_bodies.cc
         engine/sim/machine/tool_changer.cc)
build machine_fake_test "${TYPES[@]}" "${TESTING[@]}" "${MAIN[@]}" "${CLDATA[@]}" "${FIXTURES[@]}" "${INTERP[@]}" \
  "${SETUP[@]}" "${HEIGHTMAP[@]}" "${DEXEL[@]}" engine/fakes/fake_collision_world.cc "${MACHINE[@]}" \
  engine/sim/machine/test_setup.cc \
  engine/sim/machine/det_trig_test.cc engine/sim/machine/height_bound_test.cc engine/sim/machine/kinematics_test.cc \
  engine/sim/machine/machine_sim_fake_test.cc engine/sim/machine/machine_sim_state_test.cc
# hsim web API (A4) and the hsim fault set (V9): both link the FCL CollisionWorld adapter, and
# FCL (with Eigen and libccd) is fetched and configured only by Bazel. They cannot link here, so
# they are compiled only (-fsyntax-only) to catch compile errors; run them with Bazel:
#   bazel test //app/core_api/web:hsim_api_test //tests/hsim:fault_set_test //tests/hsim:large_program_test
# The fault set runner builds Finding with partial aggregate initializers and keeps an unused
# parameter, which -Wextra rejects (Bazel does not use -Wextra): those two warnings are off for it.
compile_only() {
  local f extra=()
  while [[ $1 == -W* ]]; do extra+=("$1"); shift; done
  for f in "$@"; do echo "compile $f"; "$CXX" "${FLAGS[@]}" "${extra[@]}" -fsyntax-only "$f"; done
}
compile_only app/core_api/web/hsim_api.cc app/core_api/web/hsim_cycle_time.cc app/core_api/web/hsim_scene.cc \
  app/core_api/web/hsim_api_test.cc
compile_only -Wno-missing-field-initializers -Wno-unused-parameter \
  tests/hsim/fault_set.cc tests/hsim/hsim_json.cc tests/hsim/fault_set_test.cc
compile_only tests/hsim/large_program.cc tests/hsim/large_program_test.cc tests/hsim/large_program_bench.cc
compile_only engine/sim/machine/machine_rotary_replay_test.cc
# hsim parity baseline (RFC 0011, card C1): the dump links FCL (compile only); the text helpers run.
compile_only tests/hsim/parity/parity_dump.cc tests/hsim/parity/parity_test.cc tests/hsim/parity/parity_update.cc
build parity_text_test "${TESTING[@]}" "${MAIN[@]}" tests/hsim/parity/parity_text.cc tests/hsim/parity/parity_text_test.cc
build fake_core_test "${TYPES[@]}" "${TESTING[@]}" "${MAIN[@]}" "${CLDATA[@]}" "${FIXTURES[@]}" app/core_api/fake/fake_core.cc app/core_api/fake/fake_core_test.cc

status=0
for t in types_test cldata_test fakes_test fake_core_test cad_import_test heights_test jsonl_codec_test gcode_interpreter_test haas_dialect_test interp_rotary_test heightmap_stock_test dexel_test dexel_parity_test posted_program_check_test tools_test setup_test controller_test haas_profile_coverage_test parity_text_test cycle_time_test machine_fake_test ${SMOKE_TESTS_EXTRA[@]+"${SMOKE_TESTS_EXTRA[@]}"}; do
  echo "== $t"
  "$OUT/$t" | tail -1 || status=1
done
echo "== boundary checks"
python3 tools/checks/check_boundaries.py || status=1
python3 tools/checks/check_registry.py || status=1
python3 tools/checks/check_license_headers.py || status=1
exit $status
