// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
#include "engine/adapters/wasmtime/wasmtime_post_runtime.h"

#include <filesystem>
#include <sstream>
#include <system_error>
#include <utility>
#include <vector>

#include "engine/adapters/wasmtime/wasm_sandbox.h"
#include "engine/cldata/json.h"
#include "engine/cldata/jsonl_codec.h"

namespace cam::adapters {
namespace {

namespace fs = std::filesystem;
using cldata::json::Array;
using cldata::json::Object;
using cldata::json::Value;

constexpr int kProtocolVersion = 1;  // must match post/runtime/python/campost/driver.py
constexpr const char* kPostMount = "/post";

const char* controllerName(ControllerFamily c) {
  switch (c) {
    case ControllerFamily::kFanuc: return "fanuc";
    case ControllerFamily::kHaas: return "haas";
    case ControllerFamily::kLinuxCnc: return "linuxcnc";
    case ControllerFamily::kGrbl: return "grbl";
    case ControllerFamily::kSiemens: return "siemens";
    case ControllerFamily::kHeidenhain: return "heidenhain";
  }
  return "unknown";
}

Value axisJson(const LinearAxisLimits& a) {
  return Object{{"min", a.min}, {"max", a.max}, {"max_feed", a.maxFeed}, {"rapid_rate", a.rapidRate}};
}

Value vecJson(const Vec3& v) { return Array{v.x, v.y, v.z}; }

const char* jointTypeName(JointType t) {
  switch (t) {
    case JointType::kFixed: return "fixed";
    case JointType::kLinear: return "linear";
    case JointType::kRotary: return "rotary";
  }
  return "unknown";
}

const char* kinematicTypeName(KinematicType t) {
  switch (t) {
    case KinematicType::kUnspecified: return "unspecified";
    case KinematicType::kThreeAxis: return "three_axis";
    case KinematicType::kFourAxisTable: return "four_axis_table";
    case KinematicType::kTableTable: return "table_table";
    case KinematicType::kHeadHead: return "head_head";
    case KinematicType::kHeadTable: return "head_table";
  }
  return "unknown";
}

// RFC 0007 kinematics, in definition order. Rotary values stay in radians (rad/min for rates).
// Bodies are not sent: posts do not need meshes.
Value linksJson(const std::vector<Link>& links) {
  Array out;
  for (const Link& l : links) {
    const Joint& j = l.joint;
    out.push_back(Object{{"name", l.name},
                         {"parent", l.parent},
                         {"address", l.address},
                         {"joint", Object{{"type", jointTypeName(j.type)},
                                          {"axis", vecJson(j.axis)},
                                          {"origin", vecJson(j.origin)},
                                          {"min", j.min},
                                          {"max", j.max},
                                          {"continuous", j.continuous},
                                          {"max_feed", j.maxFeed},
                                          {"rapid_rate", j.rapidRate}}}});
  }
  return out;
}

Value machineJson(const MachineDefinition& m) {
  Array cycles;
  for (const std::string& c : m.capabilities.cycles) cycles.push_back(c);
  return Object{
      {"name", m.name},
      {"controller", controllerName(m.controller)},
      {"x", axisJson(m.x)},
      {"y", axisJson(m.y)},
      {"z", axisJson(m.z)},
      {"max_spindle_rpm", m.maxSpindleRpm},
      {"tool_capacity", m.toolCapacity},
      {"capabilities", Object{{"cycles", cycles},
                              {"cutter_compensation", m.capabilities.cutterCompensation},
                              {"arcs_ijk_incremental", m.capabilities.arcsIJKIncremental},
                              {"max_arc_sweep", m.capabilities.maxArcSweepRad},
                              {"tilted_plane", m.capabilities.tiltedPlane},
                              {"tool_center_point", m.capabilities.toolCenterPoint},
                              {"inverse_time_feed", m.capabilities.inverseTimeFeed}}},
      {"links", linksJson(m.links)},
      {"spindle", Object{{"link", m.spindle.link},
                         {"gauge_point", vecJson(m.spindle.gaugePoint)},
                         {"tool_direction", vecJson(m.spindle.toolDirection)}}},
      {"workpiece_link", m.workpieceLink},
      {"kinematic_type", kinematicTypeName(m.kinematicType)},
      {"tool_change_position", m.toolChangePosition ? vecJson(*m.toolChangePosition) : Value()},
  };
}

std::string requestLine(const char* mode, const std::string& postFile, const MachineDefinition* machine,
                        const PostProperties* properties) {
  Object props;
  if (properties != nullptr)
    for (const auto& [k, v] : *properties) props.emplace(k, v);
  Object request{{"t", "post_request"},
                 {"version", kProtocolVersion},
                 {"mode", mode},
                 {"post", std::string(kPostMount) + "/" + postFile},
                 {"machine", machine != nullptr ? machineJson(*machine) : Value()},
                 {"properties", props}};
  return cldata::json::write(request) + "\n";
}

ErrorCode codeFromProtocol(const std::string& code) {
  if (code == "parse") return ErrorCode::kParse;
  if (code == "unsupported") return ErrorCode::kUnsupported;
  if (code == "invalid_argument") return ErrorCode::kInvalidArgument;
  if (code == "cancelled") return ErrorCode::kCancelled;
  return ErrorCode::kInternal;
}

std::string tail(const std::string& text, std::size_t maxChars = 2000) {
  return text.size() <= maxChars ? text : "..." + text.substr(text.size() - maxChars);
}

// Real path of an existing directory: runfiles trees hold symlinks, and WASI refuses to follow
// a symlink that leaves a mounted directory.
Result<std::string> realDirectory(const std::string& path, const char* what) {
  std::error_code ec;
  const fs::path real = fs::canonical(path, ec);
  if (ec || !fs::is_directory(real, ec))
    return makeError(ErrorCode::kNotFound, std::string(what) + " is not a directory: " + path);
  return real.string();
}

}  // namespace

WasmtimePostRuntime::WasmtimePostRuntime(WasmtimePostConfig config, std::shared_ptr<const WasmSandbox> sandbox)
    : config_(std::move(config)), sandbox_(std::move(sandbox)) {}

Result<std::unique_ptr<WasmtimePostRuntime>> WasmtimePostRuntime::create(const WasmtimePostConfig& config) {
  WasmtimePostConfig resolved = config;
  auto lib = realDirectory(config.pythonLib, "Python standard library");
  if (!lib.ok()) return lib.error();
  auto api = realDirectory(config.postApi, "post API");
  if (!api.ok()) return api.error();
  std::error_code ec;
  if (!fs::is_directory(fs::path(lib.value()) / "python3.15", ec))
    return makeError(ErrorCode::kNotFound, "no python3.15 standard library in " + config.pythonLib);
  if (!fs::is_regular_file(fs::path(api.value()) / "campost" / "driver.py", ec))
    return makeError(ErrorCode::kNotFound, "no campost package in " + config.postApi);
  resolved.pythonLib = lib.value();
  resolved.postApi = api.value();
  auto sandbox = WasmSandbox::create(config.pythonWasm);
  if (!sandbox.ok()) return sandbox.error();
  return std::unique_ptr<WasmtimePostRuntime>(new WasmtimePostRuntime(resolved, sandbox.value()));
}

std::unique_ptr<WasmtimePostRuntime> WasmtimePostRuntime::share() const {
  return std::unique_ptr<WasmtimePostRuntime>(new WasmtimePostRuntime(config_, sandbox_));
}

Status WasmtimePostRuntime::load(const std::string& postPath) {
  std::error_code ec;
  const fs::path real = fs::canonical(postPath, ec);
  if (ec || !fs::is_regular_file(real, ec))
    return makeError(ErrorCode::kNotFound, "post file not found: " + postPath);
  if (real.extension() != ".py")
    return makeError(ErrorCode::kInvalidArgument, "post must be a Python .py file: " + postPath);
  postDir_ = real.parent_path().string();
  postFile_ = real.filename().string();
  auto checked = invoke(requestLine("check", postFile_, nullptr, nullptr));
  if (!checked.ok()) {
    postDir_.clear();
    postFile_.clear();
    return checked.error();
  }
  return Status::Ok();
}

Result<PostOutput> WasmtimePostRuntime::run(const cldata::Stream& stream, const MachineDefinition& machine,
                                            const PostProperties& properties) const {
  if (postDir_.empty()) return makeError(ErrorCode::kInvalidArgument, "no post loaded");
  if (Status st = cldata::validate(stream); !st.ok())
    return makeError(ErrorCode::kInvalidArgument, "invalid CLData stream: " + st.error().message);
  std::ostringstream input;
  input << requestLine("run", postFile_, &machine, &properties);
  if (Status st = cldata::JsonLinesCodec().write(stream, input); !st.ok()) return st.error();
  return invoke(input.str());
}

Result<PostOutput> WasmtimePostRuntime::invoke(const std::string& stdinBytes) const {
  SandboxRequest request;
  request.argv = {"python", "-S", "-m", "campost.driver"};
  request.env = {
      {"PYTHONHOME", "/py"},           {"PYTHONPATH", "/api"},
      {"PYTHONHASHSEED", "0"},         {"PYTHONDONTWRITEBYTECODE", "1"},
      {"PYTHONSAFEPATH", "1"},         {"PYTHONUTF8", "1"},
      {"PYTHONIOENCODING", "utf-8"},
  };
  request.stdinBytes = stdinBytes;
  request.mounts = {{config_.pythonLib, "/py/lib"}, {config_.postApi, "/api"}, {postDir_, kPostMount}};
  request.fuel = config_.fuel;
  request.memoryBytes = config_.memoryBytes;
  request.maxOutputBytes = config_.maxOutputBytes;

  auto ran = sandbox_->run(request);
  if (!ran.ok()) return ran.error();
  const SandboxResult& r = ran.value();
  using Stop = SandboxResult::Stop;
  if (r.stop == Stop::kFuel)
    return makeError(ErrorCode::kCancelled, "post stopped: execution budget (fuel) used up; is it in an endless loop?");
  if (r.stop == Stop::kOutputLimit)
    return makeError(ErrorCode::kCancelled, "post stopped: output larger than " +
                                                std::to_string(config_.maxOutputBytes) + " bytes");

  // Protocol: JSON lines on stderr, the last one {"t":"done"} or {"t":"error",...}.
  PostOutput output;
  std::string unexpected;
  const Value* last = nullptr;
  std::vector<Value> messages;
  std::istringstream lines(r.err);
  for (std::string line; std::getline(lines, line);) {
    auto parsed = cldata::json::parse(line);
    if (!parsed.ok() || !parsed.value().isObject()) {
      unexpected += line + "\n";
      continue;
    }
    messages.push_back(parsed.value());
  }
  for (const Value& m : messages) {
    const Object& o = m.object();
    auto t = o.find("t");
    if (t == o.end() || !t->second.isString()) continue;
    if (t->second.string() == "warning") {
      auto msg = o.find("message");
      if (msg != o.end() && msg->second.isString()) output.warnings.push_back(msg->second.string());
    } else {
      last = &m;
    }
  }
  if (last == nullptr || r.stop != Stop::kExited || r.exitCode != 0 || !unexpected.empty()) {
    std::string detail = r.stop == Stop::kTrap ? "interpreter trapped: " + r.trapMessage
                                               : "interpreter exited with status " + std::to_string(r.exitCode);
    return makeError(ErrorCode::kInternal, "post runtime failed (" + detail + "): " + tail(unexpected));
  }
  const Object& final = last->object();
  if (final.at("t").string() == "done") {
    output.program = r.out;
    return output;
  }
  auto code = final.find("code");
  auto message = final.find("message");
  const std::string codeText = code != final.end() && code->second.isString() ? code->second.string() : "";
  const std::string messageText =
      message != final.end() && message->second.isString() ? message->second.string() : "(no message)";
  return makeError(codeFromProtocol(codeText), "post: " + messageText);
}

}  // namespace cam::adapters
