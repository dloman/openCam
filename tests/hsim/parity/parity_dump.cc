// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
#include "tests/hsim/parity/parity_dump.h"

#include <cstdint>
#include <cstring>
#include <map>
#include <set>
#include <string_view>

#include "app/core_api/web/hsim_api.h"
#include "engine/adapters/fcl/fcl_collision_world.h"
#include "engine/sim/interp/gcode_interpreter.h"
#include "engine/sim/machine/machine_sim.h"
#include "engine/sim/machine/result_dump.h"
#include "engine/sim/setup/hsim_setup.h"
#include "engine/sim/setup/prerun_check.h"
#include "tests/hsim/fault_set.h"
#include "tests/hsim/hsim_json.h"
#include "tests/hsim/large_program.h"
#include "tests/hsim/parity/parity_text.h"

namespace cam::hsim::parity {
namespace {

namespace su = ::cam::sim::setup;
namespace sm = ::cam::sim::machine;

// ---------------------------------------------------------------- inputs (explicit lists)

// Fixture machine and job files (hsim_validate_setup matrix).
const std::vector<std::string> kMachineFiles = {
    "fixtures/hsim/machines/test_vmc.machine.json",
    "fixtures/hsim/machines/shop_haas_vmc.machine.json",
    "fixtures/hsim/machines/infimaker_k1.machine.json",
    "fixtures/hsim/fusion/test_vmc_inch_g53.machine.json",
    "tests/hsim/machines/test_vmc_inch.machine.json",
    "tests/hsim/machines/test_vmc_setting52.machine.json",
    "tests/hsim/machines/test_vmc_tc_xy.machine.json",
};
const std::vector<std::string> kJobFiles = {
    "fixtures/hsim/jobs/vise_basic.job.json",
    "fixtures/hsim/jobs/vise_tall.job.json",
    "fixtures/hsim/jobs/clamps_plate.job.json",
    "fixtures/hsim/jobs/shop_template.job.json",
    "fixtures/hsim/jobs/shop_vacuum_template.job.json",
    "fixtures/hsim/fusion/vise_fusion.job.json",
    "tests/hsim/jobs/vise_boring.job.json",
    "tests/hsim/jobs/vise_boring_reversed.job.json",
    "tests/hsim/jobs/vise_boring_unset.job.json",
    "tests/hsim/jobs/vise_fusion_large.job.json",
};

const std::vector<std::string> kCorpus = {
    "fixtures/gcode/haas_corpus/O00101_profile_g41.nc",   "fixtures/gcode/haas_corpus/O00102_local_sub_drill.nc",
    "fixtures/gcode/haas_corpus/O00103_main_m98.nc",      "fixtures/gcode/haas_corpus/O00104_pocket_arc_corners.nc",
    "fixtures/gcode/haas_corpus/O00105_bolt_patterns.nc", "fixtures/gcode/haas_corpus/O00106_boring_g76_g77.nc",
    "fixtures/gcode/haas_corpus/O00107_circular_pocket_g13.nc",
    "fixtures/gcode/haas_corpus/O00108_peck_ijk_dwell.nc", "fixtures/gcode/haas_corpus/O01000.nc",
};

const std::vector<std::string> kFusionPrograms = {
    "fixtures/hsim/fusion/fusion_01_pocket_drill_tap.nc",   "fixtures/hsim/fusion/fusion_02_face_bore_peck_tap.nc",
    "fixtures/hsim/fusion/fusion_03_g28_retract_g0_rapids.nc", "fixtures/hsim/fusion/fusion_f01_drill_into_vise_base.nc",
    "fixtures/hsim/fusion/fusion_r01_probe_g65.nc",          "fixtures/hsim/fusion/fusion_r02_manual_nc_message.nc",
    "fixtures/hsim/fusion/fusion_r03_work_offset_g154.nc",   "fixtures/hsim/fusion/fusion_r04_engrave_g47.nc",
    "fixtures/hsim/fusion/fusion_r05_parametric_feed.nc",    "fixtures/hsim/fusion/fusion_r06_g95_tapping.nc",
};

const std::string kTestVmc = "fixtures/hsim/machines/test_vmc.machine.json";
const std::string kShopVmc = "fixtures/hsim/machines/shop_haas_vmc.machine.json";
const std::string kK1 = "fixtures/hsim/machines/infimaker_k1.machine.json";
const std::string kFusionVmc = "fixtures/hsim/fusion/test_vmc_inch_g53.machine.json";
const std::string kViseBasic = "fixtures/hsim/jobs/vise_basic.job.json";
const std::string kFusionJob = "fixtures/hsim/fusion/vise_fusion.job.json";
const std::string kContour = "fixtures/gcode/haas_simple_contour.nc";
const std::string kLargeJob = "tests/hsim/jobs/vise_fusion_large.job.json";

// hsim_run JSON members whose strings are text for people (message tokens).
const std::set<std::string, std::less<>> kJsonMessageKeys = {"summary", "message", "assumptions", "displayNotes",
                                                             "notes", "note", "error"};

// ---------------------------------------------------------------- interpreter result

std::string vec(const Vec3& v) {
  Line l("");
  l.d(v.x).d(v.y).d(v.z);
  return l.str().substr(1, l.str().size() - 2);
}

void dumpMotion(std::string& o, std::size_t index, const sim::Motion& m) {
  Line l("motion");
  l.i(static_cast<long long>(index)).i(static_cast<int>(m.kind)).k("from").k(vec(m.from)).k("to").k(vec(m.to))
      .k("center").k(vec(m.center)).k("plane").i(static_cast<int>(m.plane)).k("ccw").b(m.ccw).k("feed").d(m.feed)
      .k("src").t(m.program).i(m.line).k("tool").i(m.tool).k("rpm").d(m.spindleRpm).k("on").b(m.spindleOn)
      .k("cycle").b(m.fromCycle).k("wcs").t(m.wcs).k("comp").b(m.cutterComp).k("programmed")
      .k(vec(m.programmedTo)).k("G43").b(m.lengthComp).k("H").i(m.hRegister).k("D").i(m.dRegister)
      .k("G91").b(m.incremental).k("M06").b(m.toolChangeBlock).k("T").i(m.requestedTool).k("dir")
      .i(m.spindleDirection).k("oriented").b(m.spindleOriented).k("flood").b(m.floodCoolant).k("tsc")
      .b(m.throughSpindleCoolant).k("G28").b(m.g28Block).k("G53").b(m.g53Block).k("cycleCode").i(m.cycleCode)
      .k("pattern").i(m.patternCode).k("machine").b(m.machineCoords).k(vec(m.machineTo)).k("shift")
      .k(vec(m.localShift)).k("offsetChanges").i(static_cast<long long>(m.offsetChanges)).k("words")
      .b(m.xWord).b(m.yWord).b(m.zWord).k("rotary").t(m.rotaryWords);
  for (const auto& [a, v] : m.rotaryFrom) l.t(a).d(v);
  l.k("->");
  for (const auto& [a, v] : m.rotaryTo) l.t(a).d(v);
  o += l.str();
}

void dumpInterp(std::string& o, std::string_view program, const sim::InterpOptions& options) {
  sim::InterpFailure failure;
  auto r = sim::interpret(program, options, &failure);
  if (!r.ok()) {
    o += Line("interp refused").t(sim::refusalKindName(failure.kind)).m(r.error().message).str();
    return;
  }
  const sim::InterpResult& ir = r.value();
  o += Line("interp ok").k("program").t(ir.programNumber).k("end").b(ir.reachedEnd).k("motions")
           .i(static_cast<long long>(ir.motions.size())).k("events").i(static_cast<long long>(ir.events.size()))
           .k("offsetChanges").i(static_cast<long long>(ir.offsetChanges.size())).k("warnings")
           .i(static_cast<long long>(ir.warnings.size())).str();
  for (const std::string& w : ir.warnings) o += Line("warning").m(w).str();
  for (std::size_t k = 0; k < ir.motions.size(); ++k) dumpMotion(o, k, ir.motions[k]);
  for (const sim::OffsetChange& c : ir.offsetChanges)
    o += Line("offset").i(static_cast<int>(c.kind)).t(c.program).i(c.line).t(c.target).b(c.incremental)
             .k(vec(c.xyz)).d(c.value).i(static_cast<long long>(c.motionIndex)).str();
  for (const sim::InterpEvent& e : ir.events) {
    Line l("event");
    l.i(static_cast<int>(e.kind)).t(e.program).i(e.line).i(static_cast<long long>(e.motionIndex)).k("tool")
        .i(e.tool).k("P").d(e.dwellP).b(e.dwellPHasDecimal).k("s").d(e.dwellSeconds).k("stops").b(e.stops)
        .b(e.switchKnown).k("G43").b(e.lengthComp).k("H").i(e.hRegister).k("dir").i(e.spindleDirection)
        .k("cycle").i(e.cycleCode).k("text");
    if (e.kind == sim::EventKind::kNote) l.m(e.text);
    else l.t(e.text);
    o += l.str();
  }
}

// ---------------------------------------------------------------- one program through the pipeline

void dumpFindings(std::string& o, const std::vector<Finding>& findings) {
  for (const Finding& f : findings) {
    Line l("finding");
    l.t(f.kind).i(f.line).k("warning").b(f.warning).k("bd").t(f.blockDelete).k("axis").t(f.axis).k("bodies");
    for (const auto& b : f.bodies) l.t(b);
    l.k("roles");
    for (const auto& r : f.roles) l.t(r);
    l.k("message").m(f.message);
    o += l.str();
  }
}

// Pre-run issues, simulation inputs and the interpreter for one block delete position.
void dumpPrerunAndInterp(std::string& o, std::string_view program, const su::Setup& setup) {
  const su::ProgramUsage usage = su::scanProgramUsage(program, "", setup.machine.profile.blockDelete);
  for (const su::Issue& i : su::prerunCheck(setup, usage))
    o += Line("prerun").t(su::issueKindName(i.kind)).t(su::severityName(i.severity)).t(i.program).i(i.line)
             .m(i.message).str();
  auto inputs = su::buildSimulationInputs(setup, {});
  if (!inputs.ok()) {
    o += Line("inputs error").m(inputs.error().message).str();
    return;
  }
  sim::InterpOptions options = inputs.value().options;
  options.mainProgramName = "";  // as the web app and the V9 runner
  dumpInterp(o, program, options);
}

void dumpPipeline(std::string& o, std::string_view program, const Result<su::Setup>& setup) {
  if (!setup.ok()) {
    o += Line("setup error").m(setup.error().message).str();
    return;
  }
  const su::Setup& s = setup.value();
  std::vector<su::BlockDeleteRun> runs = {su::BlockDeleteRun::kBoth};
  if (s.machine.profile.blockDeleteEither) runs = su::blockDeleteRuns(s.machine.profile, su::scanProgramUsage(program, "", true));
  for (su::BlockDeleteRun run : runs) {
    const bool split = s.machine.profile.blockDeleteEither;
    o += Line("-- prerun+interp").k("blockDelete").t(split ? su::blockDeleteRunName(run) : "fixed").str();
    dumpPrerunAndInterp(o, program, split ? su::withBlockDelete(s, run) : s);
  }
  o += "-- findings\n";
  dumpFindings(o, runToday(program, s));
  o += "-- machine\n";
  const sm::CollisionWorldFactory fcl = [] { return adapters::makeFclCollisionWorld(); };
  auto r = sm::runProgramOnMachine(s, program, "", {}, fcl, sm::SimOptions{});
  if (!r.ok()) {
    o += Line("run error").m(r.error().message).str();
    return;
  }
  o += tagMachineDump(sm::dumpResult(r.value()), static_cast<int>(sim::EventKind::kNote));
}

// ---------------------------------------------------------------- hsim_run

std::string arrayType(const Json& a) {
  const Json* t = a.find("type");
  return t && t->isString() ? t->string : "";
}

void dumpHsimRun(std::string& o, const std::string& title, const std::string& machine, const std::string& job,
                 const std::string& program) {
  o += "== hsim_run " + title + "\n";
  const std::string json = hsim_run(machine.c_str(), job.c_str(), program.c_str(), 0, nullptr, nullptr);
  const std::string blob(reinterpret_cast<const char*>(hsim_result_data()), hsim_result_data_size());
  o += layoutJson(json, kJsonMessageKeys);
  o += Line("-- blob").k("bytes").i(static_cast<long long>(blob.size())).k("fnv1a64").k(fnv1a64(blob)).str();
  auto parsed = parseJson(json);
  const Json* binary = parsed.ok() ? parsed.value().find("binary") : nullptr;
  const Json* arrays = binary ? binary->find("arrays") : nullptr;
  if (arrays == nullptr || !arrays->isArray()) return;
  static const std::map<std::string, std::size_t> kSize = {{"u8", 1}, {"i32", 4}, {"u32", 4}, {"f32", 4}, {"f64", 8}};
  for (const Json& a : arrays->elements) {
    const Json* name = a.find("name");
    const Json* offset = a.find("offset");
    const Json* length = a.find("length");
    auto size = kSize.find(arrayType(a));
    if (!name || !offset || !length || size == kSize.end()) {
      o += "array (malformed entry)\n";
      continue;
    }
    const auto off = static_cast<std::size_t>(offset->number);
    const auto bytes = static_cast<std::size_t>(length->number) * size->second;
    const std::string_view data = off + bytes <= blob.size() ? std::string_view(blob).substr(off, bytes) : "";
    o += Line("array").t(name->string).t(arrayType(a)).i(static_cast<long long>(length->number)).k(fnv1a64(data)).str();
  }
}

// ---------------------------------------------------------------- the golden files

std::string hsimCases(ReadFile read) {
  std::string o;
  auto m = loadManifest(read);
  if (!m.ok()) return Line("manifest error").m(m.error().message).str();
  for (const FaultCase& c : m.value().faults) {
    o += Line("== fault").t(c.id).t(c.fault).t(c.program).str();
    dumpPipeline(o, c.programText, loadSetupForCase(read, m.value(), c));
  }
  for (const CleanCase* c : m.value().allClean()) {
    o += Line("== clean").t(c->id).t(c->program).str();
    dumpPipeline(o, c->programText, loadSetupForCase(read, m.value(), *c));
  }
  return o;
}

std::string largeProgram(ReadFile read) {
  std::string o;
  const std::string program = fusionStyleLargeProgram(largeProgramPreset("1k"));
  std::size_t lines = 0;
  for (char c : program) lines += c == '\n';
  o += Line("== large_program preset").t("1k").k("lines").i(static_cast<long long>(lines)).k("bytes")
           .i(static_cast<long long>(program.size())).k("fnv1a64").k(fnv1a64(program)).str();
  dumpPipeline(o, program, loadSetup(read, kFusionVmc, kLargeJob));
  dumpHsimRun(o, "large_program 1k", read(kFusionVmc), read(kLargeJob), program);
  return o;
}

std::string hsimApi(ReadFile read) {
  std::string o;
  struct Run {
    std::string machine, job, program;
  };
  std::vector<Run> runs = {
      {kTestVmc, kViseBasic, kContour},
      {kTestVmc, kViseBasic, "fixtures/gcode/haas_peck_drill.nc"},
      {kTestVmc, kViseBasic, "app/web/examples/hsim_fixture_crash.nc"},
      {kTestVmc, kViseBasic, "app/web/examples/hsim_g53_offsets.nc"},
      {kTestVmc, kViseBasic, "app/web/examples/hsim_missing_g43.nc"},
      {kTestVmc, kViseBasic, "app/web/examples/hsim_unknown_code.nc"},
      {kTestVmc, "fixtures/hsim/jobs/vise_tall.job.json", kContour},
      {kTestVmc, "fixtures/hsim/jobs/clamps_plate.job.json", kContour},
      {kShopVmc, "fixtures/hsim/jobs/shop_template.job.json", kContour},
      {kShopVmc, "fixtures/hsim/jobs/shop_vacuum_template.job.json", kContour},
      {kK1, kViseBasic, kContour},
  };
  for (const std::string& p : kCorpus) runs.push_back({kTestVmc, kViseBasic, p});
  for (const std::string& p : kFusionPrograms) runs.push_back({kFusionVmc, kFusionJob, p});
  for (const Run& r : runs)
    dumpHsimRun(o, r.machine + " " + r.job + " " + r.program, read(r.machine), read(r.job), read(r.program));
  // hsim_validate_setup: the whole JSON for every machine file with vise_basic and for every job
  // file with test_vmc; for the other pairs only whether each file read (and the reader's error).
  for (const std::string& mf : kMachineFiles)
    for (const std::string& jf : kJobFiles) {
      const std::string json = hsim_validate_setup(read(mf).c_str(), read(jf).c_str());
      o += "== hsim_validate_setup " + mf + " " + jf + "\n";
      if (jf == kViseBasic || mf == kTestVmc) {
        o += layoutJson(json, kJsonMessageKeys);
        continue;
      }
      auto parsed = parseJson(json);
      if (!parsed.ok()) {
        o += Line("invalid").m(parsed.error().message).str();
        continue;
      }
      for (const char* file : {"machine", "job"}) {
        const Json* f = parsed.value().find(file);
        const Json* ok = f ? f->find("ok") : nullptr;
        const Json* error = f ? f->find("error") : nullptr;
        Line l(file);
        l.k("ok").b(ok && ok->kind == Json::Kind::kBool && ok->boolean);
        if (error && error->isString()) l.k("error").m(error->string);
        o += l.str();
      }
      const Json* setup = parsed.value().find("setup");
      o += Line("setup").k(setup && setup->isObject() ? "object" : "null").str();
    }
  return o;
}

// The corpus job: D table, G54 and G52 at program start, the corpus subprogram. Job data, not a
// machine's: it is the same for every machine file and goes into the options after the machine
// file's settings.
void addCorpusJob(sim::InterpOptions& o, ReadFile read) {
  for (int d = 1; d <= 20; ++d) o.dOffsets[d] = 10.0;
  o.homeWorkOffsets["G54"] = Vec3{-300.0, -200.0, -400.0};
  o.homeG52AtStart = Vec3{0.0, 0.0, 0.0};
  o.subprograms[1000] = read("fixtures/gcode/haas_corpus/O01000.nc");
}

// One block alone through the interpreter: "accepted" (ok, or refused by anything but the generic
// unsupported refusal) or nothing for the generic refusals.
void probe(std::string& o, const std::string& label, const std::string& block, const sim::InterpOptions& options,
           const std::string& generic) {
  sim::InterpFailure failure;
  auto r = sim::interpret(block + "\n", options, &failure);
  if (!r.ok()) {
    if (failure.kind == sim::RefusalKind::kUnsupportedCode || failure.kind == sim::RefusalKind::kUnsupportedWord)
      if (r.error().message == "line 1: " + generic) return;
    o += Line("probe").t(label).t(block).t(sim::refusalKindName(failure.kind)).m(r.error().message).str();
    return;
  }
  o += Line("probe").t(label).t(block).t("ok").k("motions").i(static_cast<long long>(r.value().motions.size()))
           .k("events").i(static_cast<long long>(r.value().events.size())).k("warnings")
           .i(static_cast<long long>(r.value().warnings.size())).str();
}

std::string fmtCode(int x10) {
  return std::to_string(x10 / 10) + (x10 % 10 ? "." + std::to_string(x10 % 10) : "");
}

// Everything machine-dependent comes from a machine file (founder, 2026-12-30: goldens that depend
// on the machine are per machine file). Per fixture machine file and block delete position, the
// options are buildSimulationInputs' (as the pipeline makes them) plus the corpus job.
std::string interpOnly(ReadFile read) {
  std::string o;
  for (const std::string& path : kMachineFiles) {
    auto machine = su::parseMachineFile(read(path));
    if (!machine.ok()) {
      o += Line("== machine").t(path).str();
      o += Line("machine error").m(machine.error().message).str();
      continue;
    }
    su::MachineFile machineFile = std::move(machine).value();
    attachProfile(read, path, machineFile);  // a /4 file's controller profile (fault_set.h)
    const su::Setup setup{std::move(machineFile), su::JobFile{}};
    const bool split = setup.machine.profile.blockDeleteEither;
    const std::vector<su::BlockDeleteRun> runs =
        split ? std::vector<su::BlockDeleteRun>{su::BlockDeleteRun::kOn, su::BlockDeleteRun::kOff}
              : std::vector<su::BlockDeleteRun>{su::BlockDeleteRun::kBoth};
    for (su::BlockDeleteRun run : runs) {
      o += Line("== machine").t(path).k("blockDelete").t(split ? su::blockDeleteRunName(run) : "fixed").str();
      auto inputs = su::buildSimulationInputs(split ? su::withBlockDelete(setup, run) : setup, {});
      if (!inputs.ok()) {
        o += Line("inputs error").m(inputs.error().message).str();
        continue;
      }
      sim::InterpOptions options = inputs.value().options;
      addCorpusJob(options, read);
      for (const std::string& p : kCorpus) {
        o += Line("== corpus").t(p).str();
        dumpInterp(o, read(p), options);
      }
      // The file's options, and the same with an A axis added for the rotary probe (a 3-axis file
      // has no rotary axes; a rotary /4 file's axes stay, labelled "3-axis" all the same).
      sim::InterpOptions rotary = options;
      rotary.rotaryAxes["A"] = sim::RotaryAxisOptions{};
      o += "== probe: G0-G999.9, M0-M999 and letters alone in a block; generic refusals not listed\n";
      for (const auto& [label, opts] : {std::pair<std::string, const sim::InterpOptions*>{"3-axis", &options},
                                        std::pair<std::string, const sim::InterpOptions*>{"rotary A", &rotary}}) {
        // Options the interpreter refuses before any block (the K1's placeholder profile: power-up
        // modes unset) refuse every probe the same way: one line, not one per probe.
        sim::InterpFailure before;
        if (auto empty = sim::interpret("\n", *opts, &before); !empty.ok()) {
          o += Line("probe").t(label).t("(every block)").t(sim::refusalKindName(before.kind)).m(empty.error().message).str();
          continue;
        }
        for (int g = 0; g < 10000; ++g) probe(o, label, "G" + fmtCode(g), *opts, "unsupported G code G" + fmtCode(g));
        for (int m = 0; m < 1000; ++m)
          probe(o, label, "M" + std::to_string(m), *opts, "unsupported M code M" + std::to_string(m));
        for (char c = 'A'; c <= 'Z'; ++c)
          probe(o, label, std::string(1, c) + "0.", *opts, std::string("unsupported word '") + c + "'");
      }
    }
  }
  return o;
}

}  // namespace

std::string makeGoldenFile(const std::string& name, ReadFile read) {
  std::string body;
  if (name == "hsim_cases.txt") body = hsimCases(read);
  else if (name == "large_program.txt") body = largeProgram(read);
  else if (name == "hsim_api.txt") body = hsimApi(read);
  else if (name == "interp.txt") body = interpOnly(read);
  else return "";
  return "# hsim parity baseline (tests/hsim/parity/parity_dump.h): " + name +
         ". Generated; do not edit by hand.\n" + body;
}

std::string compareGolden(const std::string& expected, const std::string& actual, CompareMode mode) {
  if (mode == CompareMode::kExact) return firstDifferences(expected, actual);
  return firstDifferences(maskMessages(expected), maskMessages(actual));
}

}  // namespace cam::hsim::parity
