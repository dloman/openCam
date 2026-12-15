// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
#include "engine/adapters/wasmtime/wasm_sandbox.h"

#include <wasi.h>
#include <wasm.h>
#include <wasmtime.h>

#include <cstring>
#include <fstream>
#include <iterator>
#include <vector>

namespace cam::adapters {
namespace {

constexpr const char* kWasiModule = "wasi_snapshot_preview1";

// Fixed instant every clock starts from: 2000-01-01T00:00:00Z, in nanoseconds.
constexpr std::uint64_t kClockBaseNs = 946684800ull * 1000000000ull;
constexpr std::uint64_t kClockStepNs = 1000;  // each read advances 1 us
constexpr std::uint64_t kRandomSeed = 0x9E3779B97F4A7C15ull;

// WASI errno values.
constexpr std::int32_t kErrnoSuccess = 0;
constexpr std::int32_t kErrnoFault = 21;
constexpr std::int32_t kErrnoNotSup = 58;
constexpr std::ptrdiff_t kOsErrorFileTooBig = 27;  // EFBIG on Linux and macOS

std::string takeErrorMessage(wasmtime_error_t* error) {
  wasm_byte_vec_t message;
  wasmtime_error_message(error, &message);
  std::string text(message.data, message.size);
  wasm_byte_vec_delete(&message);
  wasmtime_error_delete(error);
  return text;
}

std::string takeTrapMessage(wasm_trap_t* trap) {
  wasm_byte_vec_t message;
  wasm_trap_message(trap, &message);
  std::string text(message.data, message.size);
  wasm_byte_vec_delete(&message);
  wasm_trap_delete(trap);
  while (!text.empty() && text.back() == '\0') text.pop_back();
  return text;
}

// Per-run host state, reached from host functions through the store's data pointer.
struct RunState {
  std::uint64_t rng = kRandomSeed;
  std::uint64_t clockReads = 0;
  std::size_t maxOutputBytes = 0;
  bool outputOverflow = false;
};

struct OutputSink {
  std::string* buffer;
  RunState* state;
};

std::ptrdiff_t writeToSink(void* data, const unsigned char* bytes, std::size_t size) {
  auto* sink = static_cast<OutputSink*>(data);
  if (sink->buffer->size() + size > sink->state->maxOutputBytes) {
    sink->state->outputOverflow = true;
    return -kOsErrorFileTooBig;
  }
  sink->buffer->append(reinterpret_cast<const char*>(bytes), size);
  return static_cast<std::ptrdiff_t>(size);
}

RunState* runState(wasmtime_caller_t* caller) {
  return static_cast<RunState*>(wasmtime_context_get_data(wasmtime_caller_context(caller)));
}

// The guest's linear memory, bounds-checked: nullptr unless [offset, offset + size) is inside.
std::uint8_t* guestBytes(wasmtime_caller_t* caller, std::uint32_t offset, std::uint32_t size) {
  wasmtime_extern_t memory;
  if (!wasmtime_caller_export_get(caller, "memory", 6, &memory)) return nullptr;
  if (memory.kind != WASMTIME_EXTERN_MEMORY) {
    wasmtime_extern_delete(&memory);
    return nullptr;
  }
  wasmtime_context_t* context = wasmtime_caller_context(caller);
  std::uint8_t* data = wasmtime_memory_data(context, &memory.of.memory);
  const std::size_t length = wasmtime_memory_data_size(context, &memory.of.memory);
  if (offset > length || length - offset < size) return nullptr;
  return data + offset;
}

void setErrno(wasmtime_val_t* results, std::int32_t value) {
  results[0].kind = WASMTIME_I32;
  results[0].of.i32 = value;
}

// clock_time_get(id: i32, precision: i64, time_out: i32) -> errno
wasm_trap_t* clockTimeGet(void*, wasmtime_caller_t* caller, const wasmtime_val_t* args,
                          std::size_t, wasmtime_val_t* results, std::size_t) {
  std::uint8_t* out = guestBytes(caller, static_cast<std::uint32_t>(args[2].of.i32), 8);
  if (out == nullptr) {
    setErrno(results, kErrnoFault);
    return nullptr;
  }
  RunState* state = runState(caller);
  const std::uint64_t now = kClockBaseNs + kClockStepNs * state->clockReads++;
  for (int i = 0; i < 8; ++i) out[i] = static_cast<std::uint8_t>(now >> (8 * i));  // little-endian
  setErrno(results, kErrnoSuccess);
  return nullptr;
}

// random_get(buf: i32, len: i32) -> errno. xorshift64*: deterministic, not for cryptography.
wasm_trap_t* randomGet(void*, wasmtime_caller_t* caller, const wasmtime_val_t* args, std::size_t,
                       wasmtime_val_t* results, std::size_t) {
  const auto length = static_cast<std::uint32_t>(args[1].of.i32);
  std::uint8_t* out = guestBytes(caller, static_cast<std::uint32_t>(args[0].of.i32), length);
  if (out == nullptr) {
    setErrno(results, kErrnoFault);
    return nullptr;
  }
  RunState* state = runState(caller);
  for (std::uint32_t i = 0; i < length; ++i) {
    state->rng ^= state->rng >> 12;
    state->rng ^= state->rng << 25;
    state->rng ^= state->rng >> 27;
    out[i] = static_cast<std::uint8_t>((state->rng * 0x2545F4914F6CDD1Dull) >> 56);
  }
  setErrno(results, kErrnoSuccess);
  return nullptr;
}

// poll_oneoff(in: i32, out: i32, n: i32, nevents_out: i32) -> errno. Sleeping would wait on
// the host's real clock (and fuel does not count it), so it is refused.
wasm_trap_t* pollOneoff(void*, wasmtime_caller_t*, const wasmtime_val_t*, std::size_t,
                        wasmtime_val_t* results, std::size_t) {
  setErrno(results, kErrnoNotSup);
  return nullptr;
}

// Function type (params...) -> i32. The caller deletes it.
wasm_functype_t* functionType(const std::vector<wasm_valkind_t>& params) {
  std::vector<wasm_valtype_t*> paramTypes;
  for (wasm_valkind_t kind : params) paramTypes.push_back(wasm_valtype_new(kind));
  wasm_valtype_vec_t paramVec, resultVec;
  wasm_valtype_vec_new(&paramVec, paramTypes.size(), paramTypes.data());
  wasm_valtype_t* result = wasm_valtype_new(WASM_I32);
  wasm_valtype_vec_new(&resultVec, 1, &result);
  return wasm_functype_new(&paramVec, &resultVec);
}

}  // namespace

struct WasmSandbox::Impl {
  wasm_engine_t* engine = nullptr;
  wasmtime_module_t* module = nullptr;
  wasmtime_linker_t* linker = nullptr;

  ~Impl() {
    if (linker != nullptr) wasmtime_linker_delete(linker);
    if (module != nullptr) wasmtime_module_delete(module);
    if (engine != nullptr) wasm_engine_delete(engine);
  }
};

WasmSandbox::WasmSandbox(std::unique_ptr<Impl> impl) : impl_(std::move(impl)) {}
WasmSandbox::~WasmSandbox() = default;

Result<std::shared_ptr<const WasmSandbox>> WasmSandbox::create(const std::string& wasmPath) {
  std::ifstream file(wasmPath, std::ios::binary);
  if (!file) return makeError(ErrorCode::kNotFound, "cannot read WebAssembly module " + wasmPath);
  const std::vector<std::uint8_t> bytes((std::istreambuf_iterator<char>(file)),
                                        std::istreambuf_iterator<char>());

  auto impl = std::make_unique<Impl>();
  wasm_config_t* config = wasm_config_new();
  wasmtime_config_consume_fuel_set(config, true);
  wasmtime_config_cranelift_nan_canonicalization_set(config, true);
  impl->engine = wasm_engine_new_with_config(config);  // takes ownership of config
  if (impl->engine == nullptr) return makeError(ErrorCode::kInternal, "cannot create Wasmtime engine");

  if (wasmtime_error_t* e = wasmtime_module_new(impl->engine, bytes.data(), bytes.size(), &impl->module))
    return makeError(ErrorCode::kInternal, "cannot compile " + wasmPath + ": " + takeErrorMessage(e));

  impl->linker = wasmtime_linker_new(impl->engine);
  if (wasmtime_error_t* e = wasmtime_linker_define_wasi(impl->linker))
    return makeError(ErrorCode::kInternal, "cannot define WASI: " + takeErrorMessage(e));

  // Replace the WASI functions that would expose the host's clock, entropy, or sleep.
  wasmtime_linker_allow_shadowing(impl->linker, true);
  struct Override {
    const char* name;
    std::vector<wasm_valkind_t> params;
    wasmtime_func_callback_t callback;
  };
  const Override overrides[] = {
      {"clock_time_get", {WASM_I32, WASM_I64, WASM_I32}, clockTimeGet},
      {"random_get", {WASM_I32, WASM_I32}, randomGet},
      {"poll_oneoff", {WASM_I32, WASM_I32, WASM_I32, WASM_I32}, pollOneoff},
  };
  for (const Override& o : overrides) {
    wasm_functype_t* type = functionType(o.params);
    wasmtime_error_t* e = wasmtime_linker_define_func(impl->linker, kWasiModule, std::strlen(kWasiModule),
                                                      o.name, std::strlen(o.name), type, o.callback,
                                                      nullptr, nullptr);
    wasm_functype_delete(type);
    if (e != nullptr)
      return makeError(ErrorCode::kInternal, std::string("cannot override ") + o.name + ": " + takeErrorMessage(e));
  }
  wasmtime_linker_allow_shadowing(impl->linker, false);
  return std::shared_ptr<const WasmSandbox>(new WasmSandbox(std::move(impl)));
}

Result<SandboxResult> WasmSandbox::run(const SandboxRequest& request) const {
  SandboxResult result;
  RunState state;
  state.maxOutputBytes = request.maxOutputBytes;
  OutputSink outSink{&result.out, &state};
  OutputSink errSink{&result.err, &state};

  wasmtime_store_t* store = wasmtime_store_new(impl_->engine, &state, nullptr);
  struct StoreGuard {
    wasmtime_store_t* store;
    ~StoreGuard() { wasmtime_store_delete(store); }
  } guard{store};
  // Limits: linear memory size in bytes; tables, instances and memories unlimited (-1).
  wasmtime_store_limiter(store, request.memoryBytes, -1, -1, -1, -1);
  wasmtime_context_t* context = wasmtime_store_context(store);
  if (wasmtime_error_t* e = wasmtime_context_set_fuel(context, request.fuel))
    return makeError(ErrorCode::kInternal, "cannot set fuel: " + takeErrorMessage(e));

  wasi_config_t* wasi = wasi_config_new();
  std::vector<const char*> argv;
  for (const std::string& a : request.argv) argv.push_back(a.c_str());
  std::vector<const char*> envNames, envValues;
  for (const auto& [name, value] : request.env) {
    envNames.push_back(name.c_str());
    envValues.push_back(value.c_str());
  }
  if (!wasi_config_set_argv(wasi, argv.size(), argv.data()) ||
      !wasi_config_set_env(wasi, envNames.size(), envNames.data(), envValues.data())) {
    wasi_config_delete(wasi);
    return makeError(ErrorCode::kInvalidArgument, "sandbox arguments or environment are not valid UTF-8");
  }
  wasm_byte_vec_t input;
  wasm_byte_vec_new(&input, request.stdinBytes.size(), request.stdinBytes.data());
  wasi_config_set_stdin_bytes(wasi, &input);  // takes ownership of input
  wasi_config_set_stdout_custom(wasi, writeToSink, &outSink, nullptr);
  wasi_config_set_stderr_custom(wasi, writeToSink, &errSink, nullptr);
  for (const Mount& m : request.mounts) {
    if (!wasi_config_preopen_dir(wasi, m.hostDir.c_str(), m.guestPath.c_str(), /*fs_mutable=*/false)) {
      wasi_config_delete(wasi);
      return makeError(ErrorCode::kNotFound, "cannot mount " + m.hostDir + " at " + m.guestPath);
    }
  }
  if (wasmtime_error_t* e = wasmtime_context_set_wasi(context, wasi))  // takes ownership of wasi
    return makeError(ErrorCode::kInternal, "cannot configure WASI: " + takeErrorMessage(e));

  wasmtime_instance_t instance;
  wasm_trap_t* trap = nullptr;
  if (wasmtime_error_t* e = wasmtime_linker_instantiate(impl_->linker, context, impl_->module, &instance, &trap))
    return makeError(ErrorCode::kInternal, "cannot instantiate module: " + takeErrorMessage(e));
  if (trap != nullptr)
    return makeError(ErrorCode::kInternal, "module trapped while starting: " + takeTrapMessage(trap));

  wasmtime_extern_t start;
  if (!wasmtime_instance_export_get(context, &instance, "_start", 6, &start))
    return makeError(ErrorCode::kInternal, "module has no _start export");
  if (start.kind != WASMTIME_EXTERN_FUNC) {
    wasmtime_extern_delete(&start);
    return makeError(ErrorCode::kInternal, "module export _start is not a function");
  }
  wasmtime_error_t* error = wasmtime_func_call(context, &start.of.func, nullptr, 0, nullptr, 0, &trap);
  wasmtime_extern_delete(&start);

  std::uint64_t remaining = 0;
  if (wasmtime_error_t* e = wasmtime_context_get_fuel(context, &remaining)) {
    takeErrorMessage(e);
    remaining = 0;
  }
  result.fuelUsed = request.fuel - remaining;

  if (error != nullptr) {
    int status = 0;
    if (wasmtime_error_exit_status(error, &status)) {
      result.stop = SandboxResult::Stop::kExited;
      result.exitCode = status;
      wasmtime_error_delete(error);
    } else {
      result.stop = SandboxResult::Stop::kTrap;
      result.trapMessage = takeErrorMessage(error);
    }
  } else if (trap != nullptr) {
    wasmtime_trap_code_t code = 0;
    const bool outOfFuel = wasmtime_trap_code(trap, &code) && code == WASMTIME_TRAP_CODE_OUT_OF_FUEL;
    result.stop = outOfFuel ? SandboxResult::Stop::kFuel : SandboxResult::Stop::kTrap;
    result.trapMessage = takeTrapMessage(trap);
  } else {
    result.stop = SandboxResult::Stop::kExited;
    result.exitCode = 0;
  }
  if (state.outputOverflow) result.stop = SandboxResult::Stop::kOutputLimit;
  return result;
}

}  // namespace cam::adapters
