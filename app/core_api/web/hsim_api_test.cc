// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
//
// Native tests of the hsim C API version 3 revisions 1 to 4 (the same code the WebAssembly build runs), with the V7
// fixture files (fixtures/hsim). The result JSON is checked by exact substrings (the writer is
// deterministic); the binary blob through the "binary" array table.
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <utility>
#include <vector>

#include "app/core_api/web/hsim_api.h"
#include "app/core_api/web/hsim_api_testing.h"
#include "engine/testing/cam_test.h"
#include "engine/testing/data_file.h"

namespace {

std::string file(const std::string& path) { return cam::testing::readDataFile(path); }

// The number after the first occurrence of `key` (e.g. "\"totalSeconds\":"), NaN if absent.
double numberAfter(const std::string& out, const std::string& key, std::size_t from = 0) {
  const auto at = out.find(key, from);
  if (at == std::string::npos) return std::nan("");
  return std::strtod(out.c_str() + at + key.size(), nullptr);
}
std::string testMachine() { return file("fixtures/hsim/machines/test_vmc.machine.json"); }
std::string shopMachine() { return file("fixtures/hsim/machines/shop_haas_vmc.machine.json"); }
std::string viseJob() { return file("fixtures/hsim/jobs/vise_basic.job.json"); }

struct Sub {
  std::string name, text;
};

std::string run(const std::string& machine, const std::string& job, const std::string& program,
                const std::vector<Sub>& subs = {}) {
  std::vector<const char*> names, texts;
  for (const Sub& s : subs) {
    names.push_back(s.name.c_str());
    texts.push_back(s.text.c_str());
  }
  return hsim_run(machine.c_str(), job.c_str(), program.c_str(), static_cast<int32_t>(subs.size()),
                  subs.empty() ? nullptr : names.data(), subs.empty() ? nullptr : texts.data());
}
std::string run(const std::string& program) { return run(testMachine(), viseJob(), program); }

bool has(const std::string& s, const std::string& needle) { return s.find(needle) != std::string::npos; }

// Replaces the one occurrence of `from` (the test fails if there is not exactly one).
std::string edit(std::string text, const std::string& from, const std::string& to) {
  const auto at = text.find(from);
  if (at == std::string::npos || text.find(from, at + 1) != std::string::npos) {
    ::cam::testing::reportFailure(__FILE__, __LINE__, "edit: not exactly one '" + from + "'");
    return text;
  }
  return text.replace(at, from.size(), to);
}

constexpr const char* kRapidIntoStock =
    "%\nO1\nT1 M06\nG00 G90 G54 X50. Y30. S5000 M03\nG43 H01 Z5.\nG00 Z-3.\nG00 Z25.\nM30\n%\n";

// Rapid down beside the part into the fixed jaw (top Z-5): fixture contact on line 8.
constexpr const char* kFixtureContact =
    "%\nO2\nG90 G17 G40 G49 G80 G21\nT1 M06\nG00 G90 G54 X-40. Y-10. S8000 M03\nG43 H01 Z25. M08\n"
    "G00 Z-8.\nG00 X-20.\nG00 Z25.\nM30\n%\n";

// One typed array of the last result's blob, located through the JSON "binary" table.
struct ArrayRef {
  std::string type;
  std::size_t offset = 0, length = 0;
  bool found = false;
};
ArrayRef arrayRef(const std::string& out, const std::string& name) {
  ArrayRef r;
  const std::string key = "{\"name\":\"" + name + "\",\"type\":\"";
  const auto at = out.find(key);
  if (at == std::string::npos) return r;
  const char* p = out.c_str() + at + key.size();
  const char* q = std::strchr(p, '"');
  r.type.assign(p, q);
  const char* off = std::strstr(q, "\"offset\":");
  const char* len = std::strstr(q, "\"length\":");
  r.offset = std::strtoull(off + 9, nullptr, 10);
  r.length = std::strtoull(len + 9, nullptr, 10);
  r.found = true;
  return r;
}
template <typename T>
std::vector<T> readArray(const std::string& out, const std::string& name) {
  const ArrayRef r = arrayRef(out, name);
  std::vector<T> v(r.length);
  if (r.found && r.length && hsim_result_data() && r.offset + r.length * sizeof(T) <= hsim_result_data_size())
    std::memcpy(v.data(), hsim_result_data() + r.offset, r.length * sizeof(T));
  return v;
}

}  // namespace

CAM_TEST(HsimApi, Version) { CAM_EXPECT(hsim_api_version() == 3); }

CAM_TEST(HsimApi, FixtureContourIsVerified) {
  const std::string out = run(file("fixtures/gcode/haas_simple_contour.nc"));
  CAM_EXPECT(has(out, "\"apiVersion\":3,\"apiRevision\":4,\"status\":\"verified\""));
  CAM_EXPECT(has(out, "\"engineStatus\":\"verified\""));
  CAM_EXPECT(has(out, "\"issues\":[]"));
  // 17 motions: XY rapid, G43 Z25, Z5, plunge, 11 contour moves (lead-in line + arc, 4 sides,
  // 4 corners, exit arc), Z25 retract, G28 return. All simulated by V4.
  CAM_EXPECT(has(out, "\"motionCount\":17,\"simulatedMotions\":17"));
  CAM_EXPECT(has(out, "\"programNumber\":\"1001\""));
  CAM_EXPECT(has(out, "\"programs\":[\"\"]"));
  CAM_EXPECT(has(out, "\"machineId\":\"test-vmc-synthetic\""));
  CAM_EXPECT(has(out, "\"setupWcs\":\"G54\",\"workOffset\":[-350,-200,-400],\"placeholders\":[]"));
  CAM_EXPECT(has(out, "{\"name\":\"fixed jaw\",\"kind\":\"vise_jaw\",\"shape\":\"box\",\"min\":[-30,-20,-100]"));
  CAM_EXPECT(has(out, "\"stock\":{\"min\":[0,0,-20],\"max\":[100,60,0]}"));
  CAM_EXPECT(has(out, "M06 with no tool known in the spindle (line 6): the move to the tool-change position is not checked"));  // V4 assumption
}

CAM_TEST(HsimApi, CleanRunCarriesMotionsTimelineAndMeshes) {
  const std::string out = run(file("fixtures/gcode/haas_simple_contour.nc"));
  CAM_ASSERT(hsim_result_data() != nullptr);
  CAM_EXPECT(has(out, "\"binary\":{\"byteLength\":" + std::to_string(hsim_result_data_size()) + ","));
  // Per-motion arrays.
  const auto line = readArray<std::int32_t>(out, "motion/line");
  const auto kind = readArray<std::uint8_t>(out, "motion/kind");
  const auto to = readArray<float>(out, "motion/to");
  const auto t0 = readArray<double>(out, "motion/t0");
  const auto t1 = readArray<double>(out, "motion/t1");
  CAM_ASSERT(line.size() == 17 && kind.size() == 17 && to.size() == 51 && t1.size() == 17);
  CAM_EXPECT(line[0] == 7 && line[3] == 10 && line[16] == 24);
  CAM_EXPECT(kind[3] == 1 && kind[5] == 2 && kind[16] == 3);   // plunge, first arc, G28
  CAM_EXPECT(to[3 * 3 + 2] == -2.0f);                          // G01 Z-2.
  for (std::size_t i = 0; i < 17; ++i) CAM_EXPECT(t1[i] >= t0[i] && (i == 0 || t0[i] >= t1[i - 1]));
  // Plunge G01 Z-2. F300 from Z5: 7 mm at 300 mm/min = 1.4 s, plus the V8 trapezoid (accel stub
  // 2500 mm/s^2: at most v/a = 5/2500 = 0.002 s more, less with a corner speed into the lead-in).
  CAM_EXPECT(t1[3] - t0[3] > 1.4 && t1[3] - t0[3] <= 1.402 + 1e-12);
  // Timeline: joint values. The plunge ends at machine Z = -2 + G54 Z -400 + H1 95 = -307;
  // X = -10 - 350 after the lead-in; the program ends with Z at machine home.
  const auto jto = readArray<float>(out, "timeline/to");
  const auto jmotion = readArray<std::int32_t>(out, "timeline/motion");
  const auto jkind = readArray<std::uint8_t>(out, "timeline/kind");
  const auto jtool = readArray<std::int32_t>(out, "timeline/tool");
  CAM_ASSERT(!jmotion.empty() && jto.size() == 3 * jmotion.size());
  bool plunge = false;
  for (std::size_t k = 0; k < jmotion.size(); ++k)
    if (jmotion[k] == 3) plunge = std::fabs(jto[3 * k + 2] - (-307.0f)) < 1e-3f && std::fabs(jto[3 * k] - (-365.0f)) < 1e-3f;
  CAM_EXPECT(plunge);
  CAM_EXPECT(jto[jto.size() - 1] == 0.0f);
  CAM_EXPECT(jkind[0] == 5 && jtool[0] == 1);   // M06 swap first (Z already at tool change height)
  CAM_EXPECT(has(out, "\"toolChanges\":[{\"time\":0,\"nextMotion\":0,\"tool\":1,\"previousTool\":0,\"program\":\"\",\"line\":6}]"));
  // Meshes: machine body, fixtures, tool parts, stock snapshots (initial and final).
  CAM_EXPECT(has(out, "{\"name\":\"spindle_nose\",\"kind\":\"spindle\",\"subKind\":\"\",\"link\":\"head\",\"mesh\":\"body/0\"}"));
  CAM_EXPECT(has(out, "{\"name\":\"fixed jaw\",\"kind\":\"fixture\",\"subKind\":\"vise_jaw\",\"link\":\"table\""));
  CAM_EXPECT(has(out, "\"parts\":[{\"part\":\"flutes\",\"mesh\":\"tool/1/flutes\"},{\"part\":\"shank\",\"mesh\":\"tool/1/shank\"},"
                      "{\"part\":\"holder\",\"mesh\":\"tool/1/holder\"}]"));
  CAM_EXPECT(has(out, "\"reason\":\"initial\""));
  CAM_EXPECT(has(out, "\"reason\":\"end of program\""));
  const auto nose = readArray<std::uint32_t>(out, "body/0/indices");
  const auto noseP = readArray<float>(out, "body/0/positions");
  CAM_EXPECT(nose.size() % 3 == 0 && !nose.empty());
  for (std::uint32_t i : nose) CAM_EXPECT(3 * i + 2 < noseP.size());
  // The flutes hang from the gauge point (0,0,0) by the gauge length: tip at Z -95, home frame.
  const auto flutes = readArray<float>(out, "tool/1/flutes/positions");
  float lowest = 1e9f;
  for (std::size_t k = 2; k < flutes.size(); k += 3) lowest = std::min(lowest, flutes[k]);
  CAM_EXPECT(std::fabs(lowest - (-95.0f)) < 1e-4f);
  // Final stock is smaller than the 100 x 60 x 20 box (the contour cut a 2 mm step).
  CAM_EXPECT(arrayRef(out, "stock/1/indices").found);
}

CAM_TEST(HsimApi, FixturePeckDrillIsVerified) {
  const std::string out = run(file("fixtures/gcode/haas_peck_drill.nc"));
  CAM_EXPECT(has(out, "\"status\":\"verified\""));
}

CAM_TEST(HsimApi, OutputIsDeterministic) {
  const std::string prog = file("fixtures/gcode/haas_simple_contour.nc");
  const std::string a = run(prog);
  const std::vector<std::uint8_t> blobA(hsim_result_data(), hsim_result_data() + hsim_result_data_size());
  const std::string b = run(prog);
  CAM_EXPECT(a == b);
  CAM_EXPECT(blobA.size() == hsim_result_data_size() &&
             std::memcmp(blobA.data(), hsim_result_data(), blobA.size()) == 0);
  const std::string job = edit(viseJob(), "\"machine_id\": \"test-vmc-synthetic\"", "\"machine_id\": \"shop-haas-vmc\"");
  CAM_EXPECT(run(shopMachine(), job, prog) == run(shopMachine(), job, prog));
}

CAM_TEST(HsimApi, PlaceholderMachineCannotVerifyAndListsPlaceholders) {
  const std::string job = edit(viseJob(), "\"machine_id\": \"test-vmc-synthetic\"", "\"machine_id\": \"shop-haas-vmc\"");
  const std::string out = run(shopMachine(), job, file("fixtures/gcode/haas_simple_contour.nc"));
  CAM_EXPECT(has(out, "\"status\":\"cannot verify\""));
  CAM_EXPECT(has(out, "\"summary\":\"PLACEHOLDER machine file: "));
  CAM_EXPECT(has(out, "{\"stage\":\"prerun\",\"kind\":\"placeholder_data\",\"severity\":\"cannot_verify\","
                      "\"program\":\"\",\"line\":0,\"message\":\"machine value "));
  CAM_EXPECT(has(out, "\"machineId\":\"shop-haas-vmc\""));
  CAM_EXPECT(has(out, "\"placeholders\":[{\"field\":"));
  CAM_EXPECT(!has(out, "machine_mismatch"));
}

CAM_TEST(HsimApi, JobForAnotherMachineCannotVerify) {
  const std::string out = run(shopMachine(), viseJob(), file("fixtures/gcode/haas_simple_contour.nc"));
  CAM_EXPECT(has(out, "\"status\":\"cannot verify\""));
  CAM_EXPECT(has(out, "\"kind\":\"machine_mismatch\",\"severity\":\"error\""));
}

CAM_TEST(HsimApi, MissingToolIsAPrerunErrorAndCannotVerify) {
  const std::string out = run("T9 M06\nG00 G90 G54 X10. Y10.\nG43 H09 Z5.\nG01 Z-1. F100.\nM30\n");
  CAM_EXPECT(has(out, "\"status\":\"cannot verify\""));
  CAM_EXPECT(has(out, "{\"stage\":\"prerun\",\"kind\":\"unknown_tool\",\"severity\":\"error\",\"program\":\"\",\"line\":1,"));
  CAM_EXPECT(has(out, "{\"stage\":\"prerun\",\"kind\":\"missing_length_offset\",\"severity\":\"error\",\"program\":\"\",\"line\":3,"));
}

// Programs saved on a Windows PC end lines with CRLF; the result must be the same as with LF.
CAM_TEST(HsimApi, CrlfProgramGivesTheSameResult) {
  const std::string lf = file("fixtures/gcode/haas_simple_contour.nc");
  std::string crlf;
  for (char c : lf) {
    if (c == '\n') crlf += '\r';
    crlf += c;
  }
  CAM_ASSERT(crlf.size() > lf.size());
  CAM_EXPECT(run(lf) == run(crlf));
  CAM_EXPECT(has(run(crlf), "\"status\":\"verified\""));
}

CAM_TEST(HsimApi, LengthOffsetNotSetIsAPrerunError) {
  const std::string job = edit(viseJob(), "\"5\": {\"geometry\": 60.0, \"wear\": 0.0},\n", "");
  const std::string out =
      run(testMachine(), job, "T5 M06\nG00 G90 G54 X50. Y30. S5000 M03\nG43 H05 Z25.\nG00 Z30.\nG28 G91 Z0.\nM30\n");
  CAM_EXPECT(has(out, "\"status\":\"cannot verify\""));
  CAM_EXPECT(has(out, "{\"stage\":\"prerun\",\"kind\":\"missing_length_offset\",\"severity\":\"error\",\"program\":\"\","
                      "\"line\":3,\"message\":\"H5 is not set in the job\""));
}

CAM_TEST(HsimApi, WorkOffsetOutsideTravelIsAPrerunError) {
  const std::string job = edit(viseJob(), "\"G54\": [-350.0, -200.0, -400.0]", "\"G54\": [-850.0, -200.0, -400.0]");
  const std::string out = run(testMachine(), job, file("fixtures/gcode/haas_simple_contour.nc"));
  CAM_EXPECT(has(out, "\"status\":\"cannot verify\""));
  CAM_EXPECT(has(out, "{\"stage\":\"prerun\",\"kind\":\"work_offset_outside_travel\",\"severity\":\"error\",\"program\":\"\","
                      "\"line\":7,\"message\":\"G54 X-850 is outside X travel [-762, 0]\""));
}

CAM_TEST(HsimApi, WrongHForTheToolIsAPrerunError) {
  const std::string out = run("T1 M06\nG00 G90 G54 X50. Y30.\nG43 H02 Z5.\nG00 Z25.\nM30\n");
  CAM_EXPECT(has(out, "\"status\":\"cannot verify\""));
  CAM_EXPECT(has(out, "\"kind\":\"length_offset_not_tool\",\"severity\":\"error\",\"program\":\"\",\"line\":3,"));
}

CAM_TEST(HsimApi, UnknownCodeCannotVerifyWithLine) {
  const std::string out = run("%\nO1\nT1 M06\nG187 X1.\nM30\n%\n");
  CAM_EXPECT(has(out, "\"status\":\"cannot verify\""));
  CAM_EXPECT(has(out, "{\"stage\":\"simulation\",\"kind\":\"interpreter\",\"severity\":\"cannot_verify\",\"program\":\"\",\"line\":4,"));
  CAM_EXPECT(has(out, "\"motionCount\":0"));
  CAM_EXPECT(has(out, "\"engineStatus\":\"not_run\""));
  // The machine, fixtures and uncut stock are still drawn.
  CAM_EXPECT(has(out, "\"machine\":{\"drawn\":true"));
  CAM_EXPECT(has(out, "{\"name\":\"fixed jaw\",\"kind\":\"fixture\""));
  CAM_EXPECT(has(out, "\"stockSnapshots\":[{\"throughMotion\":-1,\"time\":0,\"reason\":\"initial\""));
}

CAM_TEST(HsimApi, RapidIntoStockIsAnIssueOnItsLine) {
  const std::string out = run(kRapidIntoStock);
  CAM_EXPECT(has(out, "\"status\":\"issues found\""));
  CAM_EXPECT(has(out, "\"kind\":\"rapid_into_stock\",\"severity\":\"error\",\"program\":\"\",\"line\":6,"));
  CAM_EXPECT(has(out, "\"bodies\":[\"flutes\",\"stock\"],\"roles\":[\"flutes\",\"stock\"]"));
}

CAM_TEST(HsimApi, FixtureContactIsReportedWithLineBodiesAndPosition) {
  const std::string out = run(kFixtureContact);
  CAM_EXPECT(has(out, "\"status\":\"issues found\""));
  CAM_EXPECT(has(out, "{\"stage\":\"simulation\",\"kind\":\"fixture_contact\",\"severity\":\"error\",\"program\":\"\","
                      "\"line\":8,\"message\":\"line 8: fixture_contact: flutes / fixed jaw at X-385.0099 Y-210 Z-313"));
  CAM_EXPECT(has(out, "\"motion\":3,\"bodies\":[\"flutes\",\"fixed jaw\"],\"roles\":[\"flutes\",\"fixture\"],\"distance\":"));
  CAM_EXPECT(has(out, "\"tool\":1,\"workOffset\":\"G54\",\"workOffsetValue\":[-350,-200,-400],\"lengthOffset\":1,"
                      "\"lengthOffsetValue\":95,"));
  // Placed in the viewer at V4's contact point, at a playback time inside motion 3 (line 8).
  const auto at = out.find("\"kind\":\"fixture_contact\"");
  CAM_ASSERT(at != std::string::npos);
  // The tool (tip at work X-35.0099 Y-10 Z-8; machine Z -313 = -8 - 400 + 95) touches the jaw
  // face X-30 of the fixed jaw: V4's contact point on the jaw is work (-30, -10, -8), the same
  // point in the machine frame at the contact pose, and the viewer marker sits there (setup work
  // coordinates = the motion's, G54), not at the tool tip.
  CAM_EXPECT(out.find("\"contact\":{\"machine\":[5.009885877370834,0,-408],\"work\":[-30,-10,-8],", at) != std::string::npos);
  CAM_EXPECT(out.find("\"positionWcs\":[-30,-10,-8],\"positionKind\":\"contact\",\"movingPosition\":[", at) !=
             std::string::npos);
  // The marker (workpiece-link home frame) is the contact point moved by part zero, which is
  // setupOrigin: position - positionWcs = setupOrigin.
  const double px = numberAfter(out, "\"position\":[", at);
  CAM_EXPECT_NEAR(px - (-30.0), numberAfter(out, "\"setupOrigin\":["), 1e-9);
  const auto t0 = readArray<double>(out, "motion/t0");
  const auto t1 = readArray<double>(out, "motion/t1");
  CAM_ASSERT(t0.size() == 5);
  const auto tp = out.find("\"time\":", at);
  const double time = std::atof(out.c_str() + tp + 7);
  CAM_EXPECT(time > t0[3] && time < t1[3]);
}

CAM_TEST(HsimApi, MissingLengthCompensationIsACrash) {
  // Without G43 the real tool hangs 95 mm below where the program thinks: the rapid to Z5 drives
  // the holder into the stock and the vise.
  const std::string out = run("T1 M06\nG00 G90 G54 X50. Y30.\nZ5.\nG01 Z-1. F100.\nG00 Z25.\nM30\n");
  CAM_EXPECT(has(out, "\"status\":\"issues found\""));
  CAM_EXPECT(has(out, "\"kind\":\"holder_contact\",\"severity\":\"error\",\"program\":\"\",\"line\":3,"));
  CAM_EXPECT(has(out, "(G54, no H, T1)"));
}

CAM_TEST(HsimApi, NoToolChangeBeforeFirstMoveCannotVerify) {
  const std::string out = run("G00 G90 G54 X50. Y30.\nM30\n");
  CAM_EXPECT(has(out, "\"status\":\"cannot verify\""));
  CAM_EXPECT(has(out, "\"kind\":\"cannot_verify\",\"severity\":\"cannot_verify\",\"program\":\"\",\"line\":1,"));
  CAM_EXPECT(has(out, "no tool is known in the spindle"));
}

CAM_TEST(HsimApi, G28AtProgramStartIsAccepted) {
  const std::string out =
      run("G28 G91 Z0.\nG90\nT1 M06\nG00 G90 G54 X150. Y30.\nG43 H01 Z25.\nG00 Z25.\nG28 G91 Z0.\nG90\nM30\n");
  CAM_EXPECT(has(out, "\"status\":\"verified\""));
}

CAM_TEST(HsimApi, IncrementalZFromUnknownHeightCannotVerify) {
  const std::string out = run("T1 M06\nG91 G00 Z-100.\nG90\nM30\n");
  CAM_EXPECT(has(out, "\"status\":\"cannot verify\""));
  CAM_EXPECT(has(out, "\"kind\":\"cannot_verify\",\"severity\":\"cannot_verify\",\"program\":\"\",\"line\":2,"));
}

CAM_TEST(HsimApi, LowFirstRapidCannotVerify) {
  // Lowering from tool-change height to below the stock top at an XY the program has not set.
  CAM_EXPECT(has(run("T1 M06\nG43 H01 Z-5.\nM30\n"), "\"status\":\"cannot verify\""));
}

CAM_TEST(HsimApi, OtherWorkOffsetCannotVerify) {
  const std::string out = run("T1 M06\nG00 G90 G55 X50. Y30.\nG43 H01 Z25.\nM30\n");
  CAM_EXPECT(has(out, "\"status\":\"cannot verify\""));
  CAM_EXPECT(has(out, "\"kind\":\"missing_work_offset\",\"severity\":\"error\",\"program\":\"\",\"line\":2,"));
  CAM_EXPECT(has(out, "cannot verify: G55 is not set in the job"));
}

CAM_TEST(HsimApi, MissingM30IsAWarning) {
  const std::string out = run("T1 M06\nG00 G90 G54 X150. Y30.\nG43 H01 Z25.\n");
  CAM_EXPECT(has(out, "\"status\":\"issues found\""));
  CAM_EXPECT(has(out, "\"severity\":\"warning\""));
}

CAM_TEST(HsimApi, SubprogramsAreMatchedByFileName) {
  const std::string job =
      edit(viseJob(), "\"subprograms\": []", "\"subprograms\": [{\"number\": 1000, \"path\": \"subs/O1000.nc\"}]");
  const std::string main =
      "%\nO1\nT1 M06\nG00 G90 G54 X50. Y30. S5000 M03\nG43 H01 Z25.\nM98 P1000\nG00 Z25.\nG28 G91 Z0.\nG90\nM30\n%\n";
  const std::string sub = "%\nO1000\nG00 Z5.\nG01 Z-1. F100.\nG00 Z25.\nM99\n%\n";

  // Not opened: not simulated, cannot verify.
  std::string out = run(testMachine(), job, main);
  CAM_EXPECT(has(out, "\"status\":\"cannot verify\""));
  CAM_EXPECT(has(out, "\"kind\":\"subprogram_missing\",\"severity\":\"cannot_verify\",\"program\":\"\",\"line\":0,"
                      "\"message\":\"subprogram O1000 (subs/O1000.nc) is listed in the job but its file was not opened\""));

  // Opened (a path is allowed; the last component must match): simulated through the call by V4
  // (G43 is followed into the subprogram), and motions carry the program index.
  out = run(testMachine(), job, main, {{"C:\\nc\\O1000.nc", sub}});
  CAM_EXPECT(has(out, "\"programs\":[\"\",\"O1000\"]"));
  CAM_EXPECT(has(out, "\"status\":\"verified\""));
  CAM_EXPECT(!has(out, "subprogram_missing"));
  const auto prog = readArray<std::int32_t>(out, "motion/program");
  const auto line = readArray<std::int32_t>(out, "motion/line");
  bool plunge = false;   // O1000 line 4: G01 Z-1.
  for (std::size_t k = 0; k < prog.size(); ++k) plunge = plunge || (prog[k] == 1 && line[k] == 4);
  CAM_EXPECT(plunge);

  // A fault inside the subprogram is reported on the subprogram's line.
  out = run(testMachine(), job, main, {{"O1000.nc", "%\nO1000\nG00 Z5.\nG00 Z-1.\nG00 Z25.\nM99\n%\n"}});
  CAM_EXPECT(has(out, "\"status\":\"issues found\""));
  CAM_EXPECT(has(out, "\"kind\":\"rapid_into_stock\",\"severity\":\"error\",\"program\":\"O1000\",\"line\":4,"));

  // The same name twice is ambiguous; a file the job does not list is a warning.
  out = run(testMachine(), job, main, {{"O1000.nc", sub}, {"a/O1000.nc", sub}});
  CAM_EXPECT(has(out, "\"kind\":\"subprogram_ambiguous\""));
  out = run(testMachine(), job, main, {{"O1000.nc", sub}, {"O2000.nc", sub}});
  CAM_EXPECT(has(out, "\"kind\":\"subprogram_not_in_job\",\"severity\":\"warning\""));
}

CAM_TEST(HsimApi, SubprogramNotSuppliedCannotVerifyOnItsLine) {
  const std::string out = run("T1 M06\nG00 G90 G54 X50. Y30.\nG43 H01 Z25.\nM98 P2000\nM30\n");
  CAM_EXPECT(has(out, "\"status\":\"cannot verify\""));
  CAM_EXPECT(has(out, "\"kind\":\"interpreter\",\"severity\":\"cannot_verify\",\"program\":\"\",\"line\":4,"));
  CAM_EXPECT(has(out, "O2000 was not supplied with the job"));
}

CAM_TEST(HsimApi, StlBodyCannotVerify) {
  const std::string machine = edit(testMachine(),
                                   "\"shape\": \"cylinder\", \"base_center\": [0, 0, 0], \"axis\": [0, 0, 1], \"radius\": 70, \"length\": 120",
                                   "\"shape\": \"stl\", \"path\": \"nose.stl\", \"placement\": {\"origin\": [0, 0, 0], "
                                   "\"x\": [1, 0, 0], \"y\": [0, 1, 0]}");
  const std::string out = run(machine, viseJob(), file("fixtures/gcode/haas_simple_contour.nc"));
  CAM_EXPECT(has(out, "\"status\":\"cannot verify\""));
  CAM_EXPECT(has(out, "\"kind\":\"stl_not_supported\",\"severity\":\"cannot_verify\""));
}

CAM_TEST(HsimApi, BadFilesCannotVerify) {
  CAM_EXPECT(has(run("{", viseJob(), "M30\n"), "\"status\":\"cannot verify\""));
  CAM_EXPECT(has(run("{", viseJob(), "M30\n"), "\"kind\":\"machine_file\""));
  CAM_EXPECT(has(run(testMachine(), "not json", "M30\n"), "\"kind\":\"job_file\""));
  // Strict reader: unknown keys are errors.
  const std::string job = edit(viseJob(), "\"setup_wcs\": \"G54\",", "\"setup_wcs\": \"G54\", \"colour\": \"red\",");
  const std::string out = run(testMachine(), job, "M30\n");
  CAM_EXPECT(has(out, "\"status\":\"cannot verify\""));
  CAM_EXPECT(has(out, "colour"));
  // Version 1 setup JSON is retired.
  CAM_EXPECT(has(run(testMachine(), R"({"version":1,"workOffset":[0,0,0],"stock":{"min":[0,0,0],"max":[1,1,1]},"tools":[]})",
                     "M30\n"),
                 "\"kind\":\"job_file\""));
}

CAM_TEST(HsimApi, NullInputCannotVerify) {
  CAM_EXPECT(has(hsim_run(nullptr, "{}", "M30\n", 0, nullptr, nullptr), "\"status\":\"cannot verify\""));
  CAM_EXPECT(has(hsim_run("{}", "{}", "M30\n", 1, nullptr, nullptr), "\"status\":\"cannot verify\""));
  CAM_EXPECT(has(hsim_run("{}", "{}", "M30\n", -1, nullptr, nullptr), "bad subprogram file list"));
}

// ---- Revision 1: V8 cycle time, retime, setup panel, interpreter notes ----------------------

CAM_TEST(HsimApi, CycleTimeOfTheContour) {
  const std::string out = run(file("fixtures/gcode/haas_simple_contour.nc"));
  CAM_ASSERT(has(out, "\"cycleTime\":{\"available\":true,\"source\":\"V8 cycle-time estimate"));
  CAM_EXPECT(has(out, "\"events\":\"interpreter\",\"rapidOverride\":1,\"feedOverride\":1,"));
  const auto ct = out.find("\"cycleTime\":");
  const double total = numberAfter(out, "\"totalSeconds\":", ct);
  const double cutting = numberAfter(out, "\"cutting\":", ct), rapid = numberAfter(out, "\"rapid\":", ct),
               change = numberAfter(out, "\"toolChange\":", ct), dwell = numberAfter(out, "\"dwell\":", ct),
               other = numberAfter(out, "\"other\":", ct);
  CAM_EXPECT(total > 0);
  CAM_EXPECT_NEAR(cutting + rapid + change + dwell + other, total, 1e-9);
  // One tool change (T1 at program start) at the V8 default, and the spindle start/stop stubs.
  CAM_EXPECT_NEAR(change, 4.2, 1e-12);
  CAM_EXPECT(has(out, "\"perTool\":[{\"tool\":1,\"totalSeconds\":"));
  CAM_EXPECT(has(out, "\"toolChanges\":1,\"programStops\":0,\"optionalStops\":0,\"stubsUsed\":["));
  // The test machine file gives "timing" (tool change 4.2 s, spindle start 2 s, stop 1.5 s,
  // acceleration 2500 mm/s^2): those are no longer stubs. Spindle reversal and coolant have no key;
  // the settings are not in the file and are listed when used.
  CAM_EXPECT(!has(out, "{\"field\":\"tool_change_seconds\""));
  CAM_EXPECT(!has(out, "{\"field\":\"spindle_start_seconds\""));
  CAM_EXPECT(!has(out, "{\"field\":\"axes.x.accel\""));
  CAM_EXPECT(has(out, "{\"field\":\"setting_85_max_corner_rounding\",\"value\":0.254,\"unit\":\"mm\""));
  CAM_EXPECT(has(out, "{\"field\":\"setting_10_limit_rapid_50\",\"value\":0,"));
  CAM_EXPECT(has(out, "Settings 10, 44, 57 and 85 are not in the machine file"));
  // Playback times are V8's: the display total is the estimate, motions in order, the timeline
  // covers the same span, and the tool change sits in V8's tool-change interval [0, 4.2].
  CAM_EXPECT(has(out, "\"timing\":{\"model\":\"V8 cycle-time estimate"));
  CAM_EXPECT(has(out, "\"v8\":true"));
  CAM_EXPECT_NEAR(numberAfter(out, "\"totalSeconds\":", out.find("\"timing\":")), total, 1e-9);
  CAM_EXPECT(has(out, "\"toolChangeSeconds\":4.2,\"toolChangeSecondsIsPlaceholder\":false"));
  const auto t0 = readArray<double>(out, "motion/t0");
  const auto t1 = readArray<double>(out, "motion/t1");
  CAM_ASSERT(t0.size() == 17 && t1.size() == 17);
  CAM_EXPECT(t0[0] >= 4.2 - 1e-9);   // the first motion starts after the tool change
  for (std::size_t i = 1; i < 17; ++i) CAM_EXPECT(t0[i] >= t1[i - 1] - 1e-12);
  CAM_EXPECT(t1[16] <= total + 1e-9);
  const auto jt0 = readArray<double>(out, "timeline/t0");
  const auto jt1 = readArray<double>(out, "timeline/t1");
  const auto jkind = readArray<std::uint8_t>(out, "timeline/kind");
  CAM_ASSERT(!jt0.empty() && jt0.size() == jt1.size());
  for (std::size_t k = 0; k < jt0.size(); ++k) {
    CAM_EXPECT(jt1[k] >= jt0[k]);
    if (k) CAM_EXPECT(jt0[k] >= jt1[k - 1] - 1e-9);
  }
  CAM_EXPECT(jkind[0] == 5 && jt0[0] == 0.0 && std::fabs(jt1[0] - 4.2) < 1e-9);   // swap = V8 tool change
  CAM_EXPECT(jt1.back() <= total + 1e-9);
}

CAM_TEST(HsimApi, RetimeWithOverridesDoesNotSimulateAgain) {
  const std::string out = run(file("fixtures/gcode/haas_simple_contour.nc"));
  const double total = numberAfter(out, "\"totalSeconds\":", out.find("\"cycleTime\":"));
  const auto t1 = readArray<double>(out, "motion/t1");
  hsim_release();   // the app releases after copying the result; retime still works
  // 100 % gives the run's numbers exactly (same inputs, deterministic).
  const std::string same = hsim_retime(100, 100);
  CAM_EXPECT(has(same, "{\"apiVersion\":3,\"apiRevision\":4,\"ok\":true,\"motionCount\":17,\"cycleTime\":{\"available\":true"));
  CAM_EXPECT(numberAfter(same, "\"totalSeconds\":") == total);
  CAM_EXPECT(readArray<double>(same, "motion/t1") == t1);
  CAM_EXPECT(!has(same, "\"status\""));   // an estimate never carries a verdict
  // Rapid 25 %: rapids take longer, cutting the same.
  const std::string slow = hsim_retime(25, 100);
  CAM_EXPECT(has(slow, "\"rapidOverride\":0.25,\"feedOverride\":1,"));
  CAM_EXPECT(numberAfter(slow, "\"rapid\":") > numberAfter(same, "\"rapid\":"));
  CAM_EXPECT_NEAR(numberAfter(slow, "\"cutting\":"), numberAfter(same, "\"cutting\":"), 1e-9);
  CAM_EXPECT(numberAfter(slow, "\"totalSeconds\":") > total);
  // Feed 200 %: cutting is faster.
  const std::string fast = hsim_retime(100, 200);
  CAM_EXPECT(numberAfter(fast, "\"cutting\":") < numberAfter(same, "\"cutting\":"));
  const auto ft0 = readArray<double>(fast, "motion/t0");
  CAM_EXPECT(ft0.size() == 17);
  // Out of range, and after hsim_forget: not ok, no arrays.
  CAM_EXPECT(has(hsim_retime(0, 100), "\"ok\":false,\"error\":\"overrides out of range"));
  CAM_EXPECT(has(hsim_retime(100, 201), "\"ok\":false"));
  CAM_EXPECT(has(hsim_retime(std::nan(""), 100), "\"ok\":false"));
  hsim_forget();
  const std::string gone = hsim_retime(100, 100);
  CAM_EXPECT(has(gone, "\"ok\":false,\"error\":\"no program has been simulated\""));
  CAM_EXPECT(has(gone, "\"binary\":{\"byteLength\":0,\"arrays\":[]}"));
  // A run that did not interpret (unknown code) leaves nothing to retime.
  run("%\nO1\nT1 M06\nG150 X1.\nM30\n%\n");
  CAM_EXPECT(has(hsim_retime(100, 100), "\"ok\":false"));
}

CAM_TEST(HsimApi, DwellAndStopsCountInTheCycleTime) {
  const std::string base = "T1 M06\nG00 G90 G54 X50. Y30. S5000 M03\nG43 H01 Z25.\nG04 P2.5\nM00\nG00 Z30.\nG28 G91 Z0.\nM30\n";
  const std::string out = run(base);
  const auto ct = out.find("\"cycleTime\":");
  CAM_EXPECT_NEAR(numberAfter(out, "\"dwell\":", ct), 2.5, 1e-12);
  CAM_EXPECT(has(out, "\"programStops\":1,"));
}

CAM_TEST(HsimApi, SetupPanelDataForAMmJob) {
  const std::string out = run(file("fixtures/gcode/haas_simple_contour.nc"));
  CAM_EXPECT(has(out, "\"controlUnits\":\"mm\",\"lengthReference\":{\"kind\":\"tool_length\",\"offset\":0},"
                      "\"lengthCheckTolerance\":0.05,\"machinePlaceholders\":[],\"jobPlaceholders\":[],"
                      "\"workOffsets\":[{\"code\":\"G54\",\"value\":[-350,-200,-400]}"));
  CAM_EXPECT(has(out, "\"lengthRegisters\":{\"1\":{\"geometry\":95,\"wear\":0,\"total\":95}"));
  CAM_EXPECT(has(out, "\"diameterRegisters\":{\"1\":{\"geometry\":10,\"wear\":0,\"total\":10}"));
  // T1: H1 = 95, gauge 95, S = 0: implied length 95, no mismatch.
  CAM_EXPECT(has(out, "\"toolTable\":[{\"number\":1,"));
  CAM_EXPECT(has(out, "\"hTotal\":95,\"dRegister\":1,\"dTotal\":10,\"diameter\":10,"));
  CAM_EXPECT(has(out, "\"gaugeLength\":95,\"impliedLength\":95,\"lengthDifference\":0,\"lengthMismatch\":false}"));
}

CAM_TEST(HsimApi, SetupPanelDataForTheShopInchTemplate) {
  // The shop template (inch job, Haimer reference tool, every value a placeholder) on the shop machine.
  const std::string out = run(shopMachine(), file("fixtures/hsim/jobs/shop_template.job.json"),
                              file("fixtures/gcode/haas_simple_contour.nc"));
  CAM_EXPECT(has(out, "\"status\":\"cannot verify\""));
  CAM_EXPECT(has(out, "\"controlUnits\":\"inch\""));
  // Haimer length 6 in = 152.4 mm, S = -152.4; tolerance 0.002 in = 0.0508 mm (converted at load).
  CAM_EXPECT(has(out, "\"lengthReference\":{\"kind\":\"reference_tool\",\"referenceTool\":1,\"referenceGaugeLength\":"));
  CAM_EXPECT_NEAR(numberAfter(out, "\"referenceGaugeLength\":"), 152.4, 1e-9);
  CAM_EXPECT_NEAR(numberAfter(out, "\"offset\":", out.find("\"lengthReference\":")), -152.4, 1e-9);
  CAM_EXPECT_NEAR(numberAfter(out, "\"lengthCheckTolerance\":"), 0.0508, 1e-12);
  CAM_EXPECT(has(out, "\"jobPlaceholders\":[{\"field\":\"g52_at_start\",\"note\":"));
  CAM_EXPECT(has(out, "{\"field\":\"tool_length_reference.gauge_length\",\"note\":\"T1 Haimer length"));
  CAM_EXPECT(has(out, "{\"field\":\"length_check_tolerance\",\"note\":"));
  CAM_EXPECT(has(out, "\"machinePlaceholders\":[{\"field\":"));
  // T2: H2 = -2 in = -50.8 mm; implied H - S = 101.6 mm = 4.0 in = the gauge length.
  const auto t2 = out.find("{\"number\":2,");
  CAM_ASSERT(t2 != std::string::npos);
  CAM_EXPECT_NEAR(numberAfter(out, "\"hTotal\":", t2), -50.8, 1e-9);
  CAM_EXPECT_NEAR(numberAfter(out, "\"impliedLength\":", t2), 101.6, 1e-9);
  CAM_EXPECT_NEAR(numberAfter(out, "\"gaugeLength\":", t2), 101.6, 1e-9);
  CAM_EXPECT(has(out.substr(t2, out.find('}', t2) - t2 + 1), "\"lengthMismatch\":false}"));
  const auto t3 = out.find("{\"number\":3,", t2);
  CAM_ASSERT(t3 != std::string::npos);
  CAM_EXPECT_NEAR(numberAfter(out, "\"impliedLength\":", t3), 114.3, 1e-9);
}

// The shop template makes T1 (the Haimer) the reference tool: spinning it is a pre-run error on
// the M03 line; loading it to indicate is a pre-run warning on the M06 line, which still keeps
// the run from "verified".
CAM_TEST(HsimApi, ReferenceToolInSpindle) {
  const std::string job = file("fixtures/hsim/jobs/shop_template.job.json");
  const std::string spun = run(shopMachine(), job, file("fixtures/gcode/haas_simple_contour.nc"));
  CAM_EXPECT(has(spun, "{\"stage\":\"prerun\",\"kind\":\"reference_tool_in_spindle\",\"severity\":\"error\","
                       "\"program\":\"\",\"line\":7,\"message\":\"M03 turns the spindle with T1 in it"));
  const std::string probe = run(shopMachine(), job, "T1 M06\nG00 G90 G54 X0. Y0.\nT2 M06\nM30\n");
  CAM_EXPECT(has(probe, "\"status\":\"cannot verify\""));
  CAM_EXPECT(has(probe, "{\"stage\":\"prerun\",\"kind\":\"reference_tool_in_spindle\",\"severity\":\"warning\","
                        "\"program\":\"\",\"line\":1,\"message\":\"M06 loads T1, the reference tool"));
}

CAM_TEST(HsimApi, ToolTableFlagsALengthMismatch) {
  const std::string job = edit(viseJob(), "\"1\": {\"geometry\": 95.0, \"wear\": 0.0}", "\"1\": {\"geometry\": 95.5, \"wear\": 0.0}");
  const std::string out = run(testMachine(), job, file("fixtures/gcode/haas_simple_contour.nc"));
  CAM_EXPECT(has(out, "\"impliedLength\":95.5,\"lengthDifference\":0.5,\"lengthMismatch\":true}"));
  CAM_EXPECT(has(out, "\"status\":\"cannot verify\""));   // the pre-run check reports it
  CAM_EXPECT(has(out, "\"kind\":\"tool_length_mismatch\""));
}

// Status rule: an interpreter note is info. It never makes "verified" into anything else, and it
// never makes anything else into "verified".
CAM_TEST(HsimApi, InterpreterNoteIsInfoAndKeepsVerified) {
  const std::string prog =
      edit(file("fixtures/gcode/haas_simple_contour.nc"), "G90 G17 G40 G49 G80 G21\n", "G90 G17 G40 G49 G80 G21\nG187 P1\n");
  const std::string out = run(prog);
  CAM_EXPECT(has(out, "\"status\":\"verified\""));
  CAM_EXPECT(has(out, "\"engineStatus\":\"verified\""));
  CAM_EXPECT(has(out, "{\"stage\":\"simulation\",\"kind\":\"interpreter_note\",\"severity\":\"info\",\"program\":\"\",\"line\":6,"
                      "\"message\":\"line 6: G187 P1 (smoothness) accepted"));
  CAM_EXPECT(!has(out, "\"severity\":\"warning\""));
  CAM_EXPECT(has(out, "; 1 note(s)\""));
}

CAM_TEST(HsimApi, InterpreterNoteDoesNotHideOtherProblems) {
  // With a warning (no M30): still "issues found".
  const std::string warn = run("G187 P1\nT1 M06\nG00 G90 G54 X150. Y30.\nG43 H01 Z25.\n");
  CAM_EXPECT(has(warn, "\"status\":\"issues found\""));
  CAM_EXPECT(has(warn, "\"severity\":\"info\""));
  // With an unknown code later: still "cannot verify".
  const std::string cv = run("%\nO1\nG187 P1\nT1 M06\nG150 X1.\nM30\n%\n");
  CAM_EXPECT(has(cv, "\"status\":\"cannot verify\""));
  // With a pre-run problem (H for another tool): still "cannot verify".
  const std::string pre = run("G187 P1\nT1 M06\nG00 G90 G54 X50. Y30.\nG43 H02 Z5.\nG00 Z25.\nM30\n");
  CAM_EXPECT(has(pre, "\"status\":\"cannot verify\""));
  // With a contact: still "issues found".
  const std::string crash = run(edit(kFixtureContact, "G90 G17 G40 G49 G80 G21\n", "G90 G17 G40 G49 G80 G21\nG187 P1\n"));
  CAM_EXPECT(has(crash, "\"status\":\"issues found\""));
}

std::vector<std::pair<int, double>>& progressLog() {
  static std::vector<std::pair<int, double>> log;
  return log;
}

CAM_TEST(HsimApi, ProgressReportsStagesAndChangesNothing) {
  const std::string prog = file("fixtures/gcode/haas_simple_contour.nc");
  const std::string quiet = run(prog);
  progressLog().clear();
  hsim_set_progress([](int32_t stage, double fraction) { progressLog().push_back({stage, fraction}); });
  const std::string loud = run(prog);
  hsim_set_progress(nullptr);
  CAM_EXPECT(loud == quiet);
  const auto& log = progressLog();
  CAM_ASSERT(!log.empty());
  CAM_EXPECT(log.front().first == 1 && log.back().first == 6);
  // V4 (stage 4) reports its own progress: from 0, never backwards, ending at 1.
  std::vector<double> v4;
  for (std::size_t k = 0; k < log.size(); ++k) {
    if (k) CAM_EXPECT(log[k].first >= log[k - 1].first);
    CAM_EXPECT(log[k].second == -1.0 || (log[k].second >= 0.0 && log[k].second <= 1.0));
    if (log[k].first == 4) v4.push_back(log[k].second);
  }
  CAM_ASSERT(v4.size() >= 3);
  CAM_EXPECT(v4.front() == 0.0 && v4.back() == 1.0);
  for (std::size_t k = 1; k < v4.size(); ++k) CAM_EXPECT(v4[k] >= v4[k - 1]);
  // Off again: no more calls.
  progressLog().clear();
  run(prog);
  CAM_EXPECT(progressLog().empty());
}

// Revision 2: the machine timeline and the ghost paths are V4's swept paths; offset changes and
// G53 moves reach the program view / readout data.
constexpr const char* kMachinePaths =
    "T1 M06\n"                          // 1
    "G00 G90 G54 X50. Y30. S5000 M03\n" // 2  motion 0 (from an unknown X/Y)
    "G43 H01 Z25.\n"                    // 3  motion 1
    "G00 X60. Y40. Z30.\n"              // 4  motion 2: three axes at different rates -> dog-leg ghost
    "G52 X10.\n"                        // 5  local shift
    "G00 X50. Y30.\n"                   // 6  motion 3
    "G52 X0.\n"                         // 7
    "G53 G49 Z0.\n"                     // 8  motion 4: G53, machine Z 0
    "T2 M06\n"                          // 9  tool change at the end: M06 move with T1, then swap
    "M30\n";

CAM_TEST(HsimApi, MachineTimelineIsV4SweptPaths) {
  const std::string out = run(kMachinePaths);
  CAM_EXPECT(has(out, "\"apiRevision\":4"));
  CAM_EXPECT(has(out, "\"motionCount\":5,\"simulatedMotions\":5"));
  const auto jfrom = readArray<float>(out, "timeline/from");
  const auto jto = readArray<float>(out, "timeline/to");
  const auto jmotion = readArray<std::int32_t>(out, "timeline/motion");
  const auto jkind = readArray<std::uint8_t>(out, "timeline/kind");
  const auto jtool = readArray<std::int32_t>(out, "timeline/tool");
  CAM_ASSERT(!jmotion.empty() && jto.size() == 3 * jmotion.size());
  // Motion 2 ends at machine X 60 - 350, Y 40 - 200, Z 30 - 400 + 95 (H1).
  bool m2 = false, g53 = false, tcMove = false, swap2 = false;
  for (std::size_t k = 0; k < jmotion.size(); ++k) {
    if (jmotion[k] == 2)
      m2 = std::fabs(jto[3 * k] + 290.0f) < 1e-3f && std::fabs(jto[3 * k + 1] + 160.0f) < 1e-3f &&
           std::fabs(jto[3 * k + 2] + 275.0f) < 1e-3f;
    if (jmotion[k] == 4 && jkind[k] == 6) g53 = std::fabs(jto[3 * k + 2]) < 1e-6f;   // G53 Z0: machine Z 0
    if (jkind[k] == 4) tcMove = jmotion[k] == -1 && jtool[k] == 1;   // M06 move with the old tool
    if (jkind[k] == 5 && jtool[k] == 2) swap2 = k + 1 == jmotion.size();
  }
  CAM_EXPECT(m2 && g53 && swap2);
  // T2 M06 from machine Z 0 to the tool-change Z 0: no move to draw, only the swap.
  CAM_EXPECT(!tcMove);
  CAM_EXPECT(jfrom.size() == jto.size());
  CAM_EXPECT(has(out, "\"toolChanges\":[{\"time\":0,\"nextMotion\":0,\"tool\":1,\"previousTool\":0,\"program\":\"\",\"line\":1},"
                      "{\"time\":"));
  CAM_EXPECT(has(out, "\"nextMotion\":5,\"tool\":2,\"previousTool\":1,\"program\":\"\",\"line\":9}]"));

  // Ghost paths: the dog-leg of motion 2 (alternate, kind 3) and the G53 move (kind 1).
  const auto gpos = readArray<float>(out, "machinePath/positions");
  const auto gt0 = readArray<double>(out, "machinePath/t0");
  const auto gmotion = readArray<std::int32_t>(out, "machinePath/motion");
  const auto gkind = readArray<std::uint8_t>(out, "machinePath/kind");
  CAM_ASSERT(!gkind.empty() && gpos.size() == 6 * gkind.size() && gt0.size() == gkind.size() &&
             gmotion.size() == gkind.size());
  int dog = 0, g53Path = 0;
  for (std::size_t k = 0; k < gkind.size(); ++k) {
    dog += gkind[k] == 3 && gmotion[k] == 2;
    g53Path += gkind[k] == 1 && gmotion[k] == 4;
    if (k) CAM_EXPECT(gt0[k] >= gt0[k - 1]);   // sorted: playback draws a prefix
  }
  CAM_EXPECT(dog >= 2 && g53Path == 1);
  // The motion-2 ghost starts where motion 2 starts: tip at work (50, 30, 25), i.e. the workpiece-
  // link home frame point setupOrigin + (50, 30, 25).
  const double ox = numberAfter(out, "\"setupOrigin\":[");
  for (std::size_t k = 0; k < gkind.size(); ++k)
    if (gkind[k] == 3 && gmotion[k] == 2) {
      CAM_EXPECT(std::fabs(gpos[6 * k] - static_cast<float>(ox + 50.0)) < 1e-3f);
      break;
    }

  // Per-motion G53 data and the local shift, and the offset changes for the program view.
  const auto flags = readArray<std::uint8_t>(out, "motion/flags");
  const auto mto = readArray<float>(out, "motion/machineTo");
  const auto shift = readArray<float>(out, "motion/localShift");
  const auto hreg = readArray<std::int32_t>(out, "motion/hRegister");
  CAM_ASSERT(flags.size() == 5 && mto.size() == 15 && shift.size() == 15 && hreg.size() == 5);
  CAM_EXPECT((flags[4] & 16) && !(flags[3] & 16) && mto[3 * 4 + 2] == 0.0f && std::isnan(mto[3 * 4]));
  CAM_EXPECT((flags[1] & 32) && hreg[1] == 1 && !(flags[4] & 32) && hreg[4] == -1);
  CAM_EXPECT(shift[3 * 3] == 10.0f && shift[3 * 2] == 0.0f && shift[3 * 4] == 0.0f);
  CAM_EXPECT(has(out, "\"offsetChanges\":[{\"kind\":\"local_shift\",\"program\":\"\",\"line\":5,\"target\":\"G52\","
                      "\"incremental\":false,\"xyz\":[10,0,0],\"value\":null,\"motionIndex\":3},"
                      "{\"kind\":\"local_shift\",\"program\":\"\",\"line\":7,"));
}

// G28 without axis words: V4 sweeps straight, dog-leg and Z first; the viewer gets the home path
// (kind 0) and its alternates. (G49 Z135. keeps the gauge line at machine Z -265 without H.)
CAM_TEST(HsimApi, G28GhostPathsAreV4Alternates) {
  const std::string out = run("T1 M06\nG00 G90 G54 X50. Y30. S5000 M03\nG43 H01 Z25.\nG00 Z40.\nG49 G00 Z135.\nG28\nM30\n");
  const auto gkind = readArray<std::uint8_t>(out, "machinePath/kind");
  const auto gmotion = readArray<std::int32_t>(out, "machinePath/motion");
  int home = 0, alt = 0;
  for (std::size_t k = 0; k < gkind.size(); ++k) {
    home += gkind[k] == 0 && gmotion[k] == 4;
    alt += gkind[k] == 3 && gmotion[k] == 4;
  }
  CAM_EXPECT(home >= 1 && alt >= 2);   // dog-leg and Z-first (each at least two legs)
  const auto jkind = readArray<std::uint8_t>(out, "timeline/kind");
  const auto jto = readArray<float>(out, "timeline/to");
  CAM_ASSERT(!jkind.empty());
  CAM_EXPECT(jkind.back() == 3 && jto[jto.size() - 3] == 0.0f && jto[jto.size() - 2] == 0.0f && jto.back() == 0.0f);
}

// A motion V4 does not simulate has no machine path: the viewer holds the machine and says why.
CAM_TEST(HsimApi, UnsimulatedMotionHoldsTheMachine) {
  const std::string out = run("G00 G90 G54 X50. Y30.\nM30\n");   // no tool known: cannot verify
  CAM_EXPECT(has(out, "\"status\":\"cannot verify\""));
  CAM_EXPECT(has(out, "1 motion(s) were not simulated by V4 (see the issues)"));
  CAM_EXPECT(readArray<std::int32_t>(out, "timeline/motion").empty());
}

// Table setter (H = S + L): part zero is the gauge point at offset.z + S, as V4 places it.
CAM_TEST(HsimApi, TableSetterPartZeroIncludesTheSetterTop) {
  const std::string prog = file("fixtures/gcode/haas_simple_contour.nc");
  const std::string a = run(prog);
  const double za = numberAfter(a, "\"setupOrigin\":[", 0);
  const auto at = a.find("\"setupOrigin\":[");
  const std::string job = edit(viseJob(), "\"tool_length_reference\": {\"kind\": \"tool_length\"}",
                               "\"tool_length_reference\": {\"kind\": \"table_setter\", \"setter_top_z\": -300.0}");
  const std::string b = run(testMachine(), job, prog);
  const auto bt = b.find("\"setupOrigin\":[");
  CAM_ASSERT(at != std::string::npos && bt != std::string::npos);
  // X is unchanged; Z of the setup origin moves by S = -300 (the gauge point stands S lower).
  CAM_EXPECT_NEAR(numberAfter(b, "\"setupOrigin\":[", 0), za, 1e-9);
  const auto za3 = a.find(',', a.find(',', at) + 1) + 1;
  const auto zb3 = b.find(',', b.find(',', bt) + 1) + 1;
  CAM_EXPECT_NEAR(std::strtod(b.c_str() + zb3, nullptr) - std::strtod(a.c_str() + za3, nullptr), -300.0, 1e-9);
}

// G84 reversals and a G82 hole-bottom dwell reach the cycle time from the interpreter's events.
CAM_TEST(HsimApi, TapReversalsAndHoleDwellsCount) {
  const std::string out =
      run("T1 M06\nG00 G90 G54 X50. Y30. S500 M03\nG43 H01 Z25.\nG98 G82 X50. Y30. Z-1. R2. P0.75 F100.\n"
          "G80 G00 Z25.\nG98 G84 X60. Y30. Z-1. R2. F625.\nG80 G00 Z25.\nG28 G91 Z0.\nM30\n");
  const auto ct = out.find("\"cycleTime\":");
  CAM_ASSERT(ct != std::string::npos);
  CAM_EXPECT_NEAR(numberAfter(out, "\"dwell\":", ct), 0.75, 1e-12);
  CAM_EXPECT(has(out, "{\"field\":\"spindle_reverse_seconds\",\"value\":3,"));   // two reversals use the stub
}

// V4's swept paths streamed into the display (the default) give byte-identical JSON and blob to
// keeping them in V4's result and building the display afterwards.
CAM_TEST(HsimApi, StreamedSweptPathsGiveIdenticalOutput) {
  struct Case {
    std::string name, machine, job, program;
  };
  std::string toolChanges = "%\nO3\nG90 G17 G40 G49 G80 G21\nT1 M06\nG00 G90 G54 X0. Y0. S8000 M03\nG43 H01 Z25.\n";
  for (int k = 0; k < 40; ++k)
    toolChanges += "G01 Z-0.5 F300.\nX" + std::to_string(k + 10) + ". Y" + std::to_string(k % 20) + ". F1500.\n";
  toolChanges += "G00 Z25.\nT2 M06\nG00 X20. Y20.\nG43 H02 Z25.\nG01 Z-1. F200.\nX60. Y40.\nG02 X70. Y30. R10.\n"
                 "G00 Z25.\nG28 G91 Z0.\nG90\nT1 M06\nG00 X10. Y10.\nG43 H01 Z10.\nG28 G91 Z0.\nM30\n%\n";
  const std::vector<Case> cases = {
      {"contour", testMachine(), viseJob(), file("fixtures/gcode/haas_simple_contour.nc")},
      {"peck drill", testMachine(), viseJob(), file("fixtures/gcode/haas_peck_drill.nc")},
      {"machine paths", testMachine(), viseJob(), kMachinePaths},
      {"fixture contact", testMachine(), viseJob(), kFixtureContact},
      {"rapid into stock", testMachine(), viseJob(), kRapidIntoStock},
      {"unsimulated", testMachine(), viseJob(), "G00 G90 G54 X50. Y30.\nM30\n"},
      {"tool changes", testMachine(), viseJob(), toolChanges},
      {"fixture crash example", testMachine(), viseJob(), file("app/web/examples/hsim_fixture_crash.nc")},
      {"g53 example", testMachine(), viseJob(), file("app/web/examples/hsim_g53_offsets.nc")},
  };
  for (const Case& c : cases) {
    cam::hsim::setStreamSweptPathsForTesting(false);
    const std::string kept = run(c.machine, c.job, c.program);
    const std::vector<std::uint8_t> keptBlob(hsim_result_data(), hsim_result_data() + hsim_result_data_size());
    cam::hsim::setStreamSweptPathsForTesting(true);
    const std::string streamed = run(c.machine, c.job, c.program);
    const std::vector<std::uint8_t> streamedBlob(hsim_result_data(), hsim_result_data() + hsim_result_data_size());
    if (kept != streamed || keptBlob != streamedBlob)
      ::cam::testing::reportFailure(__FILE__, __LINE__, "streamed output differs: " + c.name);
    // Not trivially equal: the case draws a machine timeline (except the unsimulated one).
    if (c.name != "unsimulated") CAM_EXPECT(!readArray<std::int32_t>(streamed, "timeline/motion").empty());
  }
}

// Revision 3: hsim_validate_setup reads the files only, reports each reader's error with its field
// path, and leaves hsim_run's result alone.
CAM_TEST(HsimApi, ValidateSetupReadsFilesOnly) {
  const std::string job = file("fixtures/hsim/jobs/shop_template.job.json");
  run(kRapidIntoStock);   // a run result with a blob, which validation must leave alone
  const std::size_t blobSize = hsim_result_data_size();
  std::string out = hsim_validate_setup(shopMachine().c_str(), job.c_str());
  CAM_EXPECT(has(out, "{\"apiVersion\":3,\"apiRevision\":4,\"machine\":{\"ok\":true},\"job\":{\"ok\":true},\"setup\":{"));
  CAM_EXPECT(has(out, "\"jobPlaceholders\":[{\"field\":\"g52_at_start\""));
  // Inch job: G54 X -15 in = -381 mm.
  CAM_EXPECT(has(out, "\"workOffsets\":[{\"code\":\"G54\",\"value\":[-381,"));
  CAM_EXPECT(hsim_result_data_size() == blobSize);
  CAM_EXPECT(blobSize > 0);

  out = hsim_validate_setup(shopMachine().c_str(), edit(job, "\"flute_length\": 1.25", "\"flute_length\": -1").c_str());
  CAM_EXPECT(has(out, "\"machine\":{\"ok\":true},\"job\":{\"ok\":false,\"error\":\"job: tool_library"));
  CAM_EXPECT(has(out, "\"setup\":null}"));
  out = hsim_validate_setup(nullptr, job.c_str());
  CAM_EXPECT(has(out, "\"machine\":{\"ok\":false,\"error\":\"machine: "));
}

// Revision 4 (card C5a): hsim_convert_setup converts a /3 file only when asked, with the proof of
// engine/sim/setup/convert_v3.h; the result is what the command line converter writes (with the
// profile next to the machine file).
CAM_TEST(HsimApi, ConvertSetup) {
  const std::string v3Machine = file("fixtures/hsim/v3/shop_haas_vmc.machine.json");
  std::string out = hsim_convert_setup(v3Machine.c_str());
  CAM_EXPECT(has(out, "{\"apiVersion\":3,\"apiRevision\":4,\"ok\":true,\"kind\":\"machine\",\"converted\":true,\"text\":\"{\\n  \\\"schema\\\": \\\"hsim.machine/4\\\""));
  CAM_EXPECT(has(out, "\\\"controller_profile\\\": {\\\"path\\\": \\\"haas_classic.controller.json\\\""));
  // The /4 machine file runs as the /3 one did (hsim_run attaches the shipped profile by name).
  const std::string v4Machine = file("fixtures/hsim/machines/shop_haas_vmc.machine.json");
  out = hsim_convert_setup(v4Machine.c_str());
  CAM_EXPECT(has(out, "\"ok\":true,\"kind\":\"machine\",\"converted\":false,\"text\":"));
  const std::string v3Job = file("fixtures/hsim/v3/shop_template.job.json");
  out = hsim_convert_setup(v3Job.c_str());
  CAM_EXPECT(has(out, "\"ok\":true,\"kind\":\"job\",\"converted\":true,"));
  CAM_EXPECT(has(out, "hsim.job/4") && has(out, "\\\"units\\\": \\\"inch\\\""));
  // Refusals: the K1's /3 file (no /4 form), not a setup file, NULL.
  out = hsim_convert_setup(file("fixtures/hsim/v3/infimaker_k1.machine.json").c_str());
  CAM_EXPECT(has(out, "\"ok\":false,\"kind\":\"machine\",\"converted\":false,\"error\":\"machine: hsim.machine/3 means the Haas classic dialect"));
  CAM_EXPECT(has(hsim_convert_setup("{}"), "\"ok\":false,\"kind\":\"\",\"converted\":false,\"error\":\"not an hsim machine or job file"));
  CAM_EXPECT(has(hsim_convert_setup(nullptr), "\"ok\":false"));
}

// ---- Revision 4: block delete "either" (the operator may run the switch on or off) ----

namespace {

std::string eitherMachine() { return edit(testMachine(), "\"block_delete\": true", "\"block_delete\": \"either\""); }

// The issue object (from its "{\"stage\":" to the next issue or the end of the list) that holds
// `needle`; "" if none.
std::string issueWith(const std::string& out, const std::string& needle) {
  const auto list = out.find("\"issues\":[");
  const auto end = out.find("],\"assumptions\":", list);
  const auto at = out.find(needle, list);
  if (list == std::string::npos || at == std::string::npos || at > end) return "";
  const auto start = out.rfind("{\"stage\":", at);
  auto next = out.find(",{\"stage\":", at);
  if (next == std::string::npos || next > end) next = end;
  return out.substr(start, next - start);
}

// A "/" plunge into the stock: dangerous only with the switch OFF (line 6).
constexpr const char* kSlashPlunge =
    "%\nO11\nT1 M06\nG00 G90 G54 X50. Y30. S5000 M03\nG43 H01 Z5.\n/ G00 Z-3.\nG00 Z25.\nM30\n%\n";
// A "/" retract that is needed: skipped with the switch ON, the rapid on line 8 runs through the
// stock at Z-1.
constexpr const char* kSlashRetract =
    "%\nO12\nT1 M06\nG00 G90 G54 X50. Y30. S5000 M03\nG43 H01 Z5.\nG01 Z-1. F200.\n/ G00 Z25.\nG00 X60.\nG00 Z25.\nM30\n%\n";

}  // namespace

CAM_TEST(HsimApiBlockDelete, OffOnlyDangerIsFoundWithTheSwitchOff) {
  // A fixed switch ON skips the line: verified (what a single position would have said).
  const std::string fixedOn = run(testMachine(), viseJob(), kSlashPlunge);
  CAM_EXPECT(has(fixedOn, "\"status\":\"verified\""));
  CAM_EXPECT(has(fixedOn, "\"blockDelete\":{\"setting\":\"on\",\"blockDeleteLines\":1,\"shown\":\"on\",\"runs\":[{\"position\":\"on\""));
  CAM_EXPECT(!has(fixedOn, "\"blockDelete\":\"on\""));  // a fixed switch does not tag issues

  const std::string out = run(eitherMachine(), viseJob(), kSlashPlunge);
  CAM_EXPECT(has(out, "\"status\":\"issues found\""));
  CAM_EXPECT(has(out, "\"summary\":\"Block delete either way: checked with the switch ON (verified) and OFF (issues found). "));
  CAM_EXPECT(has(out, "\"blockDelete\":{\"setting\":\"either\",\"blockDeleteLines\":1,\"shown\":\"off\",\"runs\":[{\"position\":\"on\",\"status\":\"verified\","));
  CAM_EXPECT(has(out, "{\"position\":\"off\",\"status\":\"issues found\","));
  const std::string issue = issueWith(out, "\"kind\":\"rapid_into_stock\"");
  CAM_EXPECT(has(issue, "\"line\":6,") && has(issue, "\"blockDelete\":\"off\""));
  CAM_EXPECT(!has(issue, "\"time\":null"));  // the OFF run is shown: the issue is placed
  CAM_EXPECT(has(out, "\"assumptions\":[\"Block delete: the machine file says the operator may run the switch on or off"));
  CAM_EXPECT(run(eitherMachine(), viseJob(), kSlashPlunge) == out);  // deterministic

  // Showing the ON run changes only the display: same status and issue, now without a place.
  hsim_set_block_delete_shown(1);
  const std::string onShown = run(eitherMachine(), viseJob(), kSlashPlunge);
  hsim_set_block_delete_shown(0);
  CAM_EXPECT(has(onShown, "\"status\":\"issues found\""));
  CAM_EXPECT(has(onShown, "\"shown\":\"on\""));
  const std::string unplaced = issueWith(onShown, "\"kind\":\"rapid_into_stock\"");
  CAM_EXPECT(has(unplaced, "\"blockDelete\":\"off\"") && has(unplaced, "\"time\":null,\"position\":null,\"positionWcs\":null"));
}

CAM_TEST(HsimApiBlockDelete, OnOnlyDangerIsFoundWithTheSwitchOn) {
  const std::string fixedOff =
      run(edit(testMachine(), "\"block_delete\": true", "\"block_delete\": false"), viseJob(), kSlashRetract);
  CAM_EXPECT(has(fixedOff, "\"status\":\"verified\""));
  const std::string out = run(eitherMachine(), viseJob(), kSlashRetract);
  CAM_EXPECT(has(out, "\"status\":\"issues found\""));
  CAM_EXPECT(has(out, "\"runs\":[{\"position\":\"on\",\"status\":\"issues found\","));
  CAM_EXPECT(has(out, "{\"position\":\"off\",\"status\":\"verified\","));
  const std::string issue = issueWith(out, "\"kind\":\"rapid_into_stock\"");
  CAM_EXPECT(has(issue, "\"line\":8,") && has(issue, "\"blockDelete\":\"on\""));
  CAM_EXPECT(has(issue, "\"time\":null,\"position\":null"));  // found in the run not shown
  CAM_EXPECT(!has(out, "\"blockDelete\":\"off\""));
}

CAM_TEST(HsimApiBlockDelete, CleanProgramWithSlashLinesVerifiesInBoth) {
  std::string prog = edit(file("fixtures/gcode/haas_simple_contour.nc"), "G43 H01 Z25. M08\n", "G43 H01 Z25. M08\n/ G00 Z30.\n");
  prog = edit(prog, "M09\n", "/ G00 Z40.\nM09\n");
  const std::string out = run(eitherMachine(), viseJob(), prog);
  CAM_EXPECT(has(out, "\"status\":\"verified\""));
  CAM_EXPECT(has(out, "\"issues\":[]"));
  CAM_EXPECT(has(out, "\"blockDeleteLines\":2,\"shown\":\"off\",\"runs\":[{\"position\":\"on\",\"status\":\"verified\",\"motionCount\":17,"));
  CAM_EXPECT(has(out, "{\"position\":\"off\",\"status\":\"verified\",\"motionCount\":19,"));
  CAM_EXPECT(has(out, "\"motionCount\":19,\"simulatedMotions\":19"));  // the OFF run is shown
  // Both cycle times are reported, and they differ (two more rapids with the switch OFF).
  const double on = numberAfter(out, "{\"position\":\"on\",\"status\":\"verified\",\"motionCount\":17,\"simulatedMotions\":17,\"cycleSeconds\":");
  const double off = numberAfter(out, "{\"position\":\"off\",\"status\":\"verified\",\"motionCount\":19,\"simulatedMotions\":19,\"cycleSeconds\":");
  CAM_EXPECT(on > 0 && off > on);
  // "cycleTime" is the shown (OFF) run's.
  CAM_EXPECT_NEAR(numberAfter(out, "\"totalSeconds\":", out.find("\"cycleTime\":{")), off, 1e-9);
  const std::vector<std::uint8_t> blob(hsim_result_data(), hsim_result_data() + hsim_result_data_size());
  CAM_EXPECT(run(eitherMachine(), viseJob(), prog) == out);
  CAM_EXPECT(std::vector<std::uint8_t>(hsim_result_data(), hsim_result_data() + hsim_result_data_size()) == blob);
}

CAM_TEST(HsimApiBlockDelete, ProgramWithoutSlashLinesRunsOnce) {
  const std::string prog = file("fixtures/gcode/haas_simple_contour.nc");
  const std::string out = run(eitherMachine(), viseJob(), prog);
  CAM_EXPECT(has(out, "\"status\":\"verified\""));
  CAM_EXPECT(has(out, "\"blockDelete\":{\"setting\":\"either\",\"blockDeleteLines\":0,\"shown\":\"both\",\"runs\":[{\"position\":\"both\",\"status\":\"verified\",\"motionCount\":17,"));
  CAM_EXPECT(!has(out, "{\"position\":\"on\""));
  CAM_EXPECT(has(out, "the program has no block-delete line (\\\"/\\\"), so both positions run the same blocks and it was checked once."));
  // Issues of the one run are tagged "both".
  const std::string bad = run(eitherMachine(), viseJob(), kRapidIntoStock);
  CAM_EXPECT(has(issueWith(bad, "\"kind\":\"rapid_into_stock\""), "\"blockDelete\":\"both\""));
  CAM_EXPECT(!has(bad, "Block delete either way"));
}

// ---- review findings (review-fixes-v4) ----

// Finding C: M03 with speed 0 cuts. S0: the spindle does not turn (error, spindle_off_feed);
// M03 with no S word at all: the speed is whatever the last program left (cannot verify).
CAM_TEST(Adversarial, SpindleSpeedZeroCuts) {
  std::string prog = edit(file("fixtures/gcode/haas_simple_contour.nc"), "S9549 M03", "S0 M03");
  const std::string out = run(prog);
  CAM_EXPECT(!has(out, "\"status\":\"verified\""));
  CAM_EXPECT(has(out, "feed move with spindle speed S0: the spindle does not turn"));
  CAM_EXPECT(has(out, "\"kind\":\"spindle_off_feed\""));
  // No S and no M03: the spindle is off (unchanged behaviour).
  const std::string out2 = run(edit(file("fixtures/gcode/haas_simple_contour.nc"), "S9549 M03", ""));
  CAM_EXPECT(!has(out2, "\"status\":\"verified\""));
  CAM_EXPECT(has(out2, "feed move with the spindle stopped"));
}

CAM_TEST(Adversarial, SpindleM03WithoutAnyS) {
  const std::string out = run(edit(file("fixtures/gcode/haas_simple_contour.nc"), "S9549 M03", "M03"));
  CAM_EXPECT(!has(out, "\"status\":\"verified\""));
  CAM_EXPECT(has(out, "no S word since program start"));
  CAM_EXPECT(!has(out, "\"kind\":\"spindle_off_feed\""));
}

// Finding D (founder decision: error): S above the machine's max_spindle_rpm (12000 on the test
// machine) on the block that commands it.
CAM_TEST(Adversarial, SpindleSpeedAboveMachineMax) {
  const std::string out = run(edit(file("fixtures/gcode/haas_simple_contour.nc"), "S9549 M03", "S99000 M03"));
  CAM_EXPECT(!has(out, "\"status\":\"verified\""));
  CAM_EXPECT(has(out, "{\"stage\":\"prerun\",\"kind\":\"spindle_speed_above_max\",\"severity\":\"error\""));
  CAM_EXPECT(has(out, "S99000 is above the machine's maximum spindle speed 12000 rpm"));
  // At the maximum: fine.
  CAM_EXPECT(has(run(edit(file("fixtures/gcode/haas_simple_contour.nc"), "S9549 M03", "S12000 M03")),
                 "\"status\":\"verified\""));
}

// Finding E: the reference tool (T5, a Haimer) loaded by an M06 inside a subprogram, then spun
// by the main program. The pre-run scan followed the tool by file order and still had T1.
namespace {
std::string refToolJob() {
  // vise_basic with T5 as the reference tool (gauge 60): H = L - 60, G54 Z moved by +60 so the
  // gauge line positions are the same as with tool_length.
  std::string j = viseJob();
  j = edit(j, "\"tool_length_reference\": {\"kind\": \"tool_length\"}",
           "\"tool_length_reference\": {\"kind\": \"reference_tool\", \"tool\": 5, \"gauge_length\": 60.0}");
  j = edit(j, "\"G54\": [-350.0, -200.0, -400.0]", "\"G54\": [-350.0, -200.0, -340.0]");
  j = edit(j, "\"1\": {\"geometry\": 95.0, \"wear\": 0.0}", "\"1\": {\"geometry\": 35.0, \"wear\": 0.0}");
  j = edit(j, "\"2\": {\"geometry\": 90.0, \"wear\": 0.0}", "\"2\": {\"geometry\": 30.0, \"wear\": 0.0}");
  j = edit(j, "\"3\": {\"geometry\": 115.0, \"wear\": 0.0}", "\"3\": {\"geometry\": 55.0, \"wear\": 0.0}");
  j = edit(j, "\"5\": {\"geometry\": 60.0, \"wear\": 0.0}", "\"5\": {\"geometry\": 0.0, \"wear\": 0.0}");
  j = edit(j, "\"11\": {\"geometry\": 75.0, \"wear\": 0.0}", "\"11\": {\"geometry\": 15.0, \"wear\": 0.0}");
  j = edit(j, "\"subprograms\": []", "\"subprograms\": [{\"number\": 2000, \"path\": \"O2000.nc\"}]");
  return j;
}
}  // namespace

CAM_TEST(Adversarial, RefJobBaselineVerifies) {
  const std::string main =
      "%\nO1\nT1 M06\nG00 G90 G54 X150. Y30. S5000 M03\nG43 H01 Z25.\nM98 P2000\nG28 G91 Z0.\nG90\nM30\n%\n";
  const std::string out = run(testMachine(), refToolJob(), main, {{"O2000.nc", "%\nO2000\nG00 Z30.\nM99\n%\n"}});
  CAM_EXPECT(has(out, "\"status\":\"verified\""));
}

// No motion while the Haimer turns: V4 sees nothing; the pre-run scan no longer knows the tool
// after the M98 call (cannot verify).
CAM_TEST(Adversarial, ReferenceToolSpunAfterSubprogramM06) {
  const std::string main =
      "%\nO1\nT1 M06\nG00 G90 G54 X150. Y30. S5000 M03\nG43 H01 Z25.\nG28 G91 Z0.\nG90\nM05\nT5\nM98 P2000\n"
      "S1000 M03\nG04 P1.\nM05\nM30\n%\n";
  const std::string out = run(testMachine(), refToolJob(), main, {{"O2000.nc", "%\nO2000\nM06\nM99\n%\n"}});
  CAM_EXPECT(!has(out, "\"status\":\"verified\""));
  CAM_EXPECT(has(out, "{\"stage\":\"prerun\",\"kind\":\"reference_tool_in_spindle\",\"severity\":\"cannot_verify\""));
}

// With motion while it turns: V4 knows T5 is in the spindle (it follows the M06 in the call):
// error on the first motion with the spindle on (line 12).
CAM_TEST(Adversarial, ReferenceToolSpunAfterSubprogramM06WithMotion) {
  const std::string main =
      "%\nO1\nT1 M06\nG00 G90 G54 X150. Y30. S5000 M03\nG43 H01 Z25.\nG28 G91 Z0.\nG90\nM05\nT5\nM98 P2000\n"
      "S1000 M03\nG00 G90 G54 X150. Y40.\nG00 X120. Y30.\nM05\nM30\n%\n";
  const std::string out = run(testMachine(), refToolJob(), main, {{"O2000.nc", "%\nO2000\nM06\nM99\n%\n"}});
  CAM_EXPECT(!has(out, "\"status\":\"verified\""));
  CAM_EXPECT(has(out, "\"stage\":\"simulation\",\"kind\":\"reference_tool_in_spindle\",\"severity\":\"error\""));
  CAM_EXPECT(has(out, "line 12: the spindle turns with T5 in it"));
}

// No M06 at all: the tool left in the spindle by the last program (possibly the Haimer) is spun.
CAM_TEST(Adversarial, SpindleStartWithUnknownToolNoMotion) {
  const std::string out = run(testMachine(), refToolJob(), "%\nO1\nS1000 M03\nG04 P2.\nM05\nM30\n%\n",
                              {{"O2000.nc", "%\nO2000\nM99\n%\n"}});
  CAM_EXPECT(!has(out, "\"status\":\"verified\""));
  CAM_EXPECT(has(out, "the tool in it is not known here"));
}

// V4 in plain file order: the reference tool loaded, then an M03 block and a dwell, no motion
// while it turns (the pre-run scan also reports it by file order).
CAM_TEST(Adversarial, ReferenceToolSpunBetweenMotions) {
  const std::string main =
      "%\nO1\nT1 M06\nG00 G90 G54 X150. Y30. S5000 M03\nG43 H01 Z25.\nG28 G91 Z0.\nG90\nM05\nT5 M06\n"
      "S1000 M03\nG04 P1.\nM05\nT1 M06\nG00 G90 G54 X150. Y30. S5000 M03\nM30\n%\n";
  const std::string out = run(testMachine(), refToolJob(), main, {{"O2000.nc", "%\nO2000\nM99\n%\n"}});
  CAM_EXPECT(has(out, "\"stage\":\"simulation\",\"kind\":\"reference_tool_in_spindle\",\"severity\":\"error\""));
  CAM_EXPECT(has(out, "line 10: the spindle turns with T5 in it"));
}

// Finding G (founder decision): a program with no motion is "cannot verify" ("no motion in the
// program"), never verified.
CAM_TEST(Adversarial, EmptyProgram) {
  for (const char* p : {"", "%\n%\n", "%\nO1\nM30\n%\n", "(nothing)\n", "%\nO1\nS1000 M03\nG04 P1.\nM05\nM30\n%\n"}) {
    const std::string out = run(p);
    CAM_EXPECT(!has(out, "\"status\":\"verified\""));
    CAM_EXPECT(has(out, "no motion in the program"));
  }
  CAM_EXPECT(has(run("%\nO1\nM30\n%\n"), "\"status\":\"cannot verify\""));
}

// V13: a machine with a rotary joint runs through the pipeline without crashing and is never
// "verified" while the files do not say how the rotary axes behave. A version 4 file gives them
// (here "unset"): the interpreter takes the B word, and the machine simulation, given the same
// options, stops the run because the job does not say at which rotary position its work offsets
// were measured (work_offset_pose_deg).
CAM_TEST(HsimApi, RotaryMachineWithoutRotaryOptionsCannotVerify) {
  std::string machine = edit(testMachine(), "\"workpiece_link\": \"table\"", "\"workpiece_link\": \"tilt\"");
  machine = edit(machine, "\"kinematic_type\": \"three_axis\"", "\"kinematic_type\": \"four_axis_table\"");
  machine = edit(machine, "    {\"name\": \"head\", \"parent\": \"base\", \"address\": \"Z\",",
                 "    {\"name\": \"tilt\", \"parent\": \"table\", \"address\": \"B\",\n"
                 "     \"joint\": {\"type\": \"rotary\", \"axis\": [0, 1, 0], \"origin\": [-350, -200, -500], "
                 "\"min_deg\": -110, \"max_deg\": 110, \"max_feed_deg_per_min\": 3600, "
                 "\"rapid_rate_deg_per_min\": 7200}},\n"
                 "    {\"name\": \"head\", \"parent\": \"base\", \"address\": \"Z\",");
  // A version 4 file with a rotary joint says how it moves: unset here.
  machine = edit(machine, "  \"controller_profile\": {",
                 "  \"rotary\": {\"B\": {\"interpolation\": \"unset\", \"wrap\": \"not_continuous\"}},\n"
                 "  \"rapid_path\": \"unset\",\n  \"controller_profile\": {");
  const std::string plain = run(machine, viseJob(), file("fixtures/gcode/haas_simple_contour.nc"));
  CAM_EXPECT(has(plain, "\"status\":\"cannot verify\""));
  CAM_EXPECT(!has(plain, "\"status\":\"verified\""));
  const std::string withB = run(machine, viseJob(), "%\nO1\nT1 M06\nG0 G90 G54 B10.\nM30\n%\n");
  CAM_EXPECT(has(withB, "\"status\":\"cannot verify\""));
  CAM_EXPECT(has(withB, "\"stage\":\"simulation\",\"kind\":\"cannot_verify\""));
  CAM_EXPECT(has(withB, "is not given for B (work_offset_pose unset)"));
}
