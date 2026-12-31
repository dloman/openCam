// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
//
// The one place JavaScript calls the engine's C API (app/core_api/web/hsim_api.h, version 3,
// revisions 1 to 4).
// Used by worker.js in the browser and by tools/wasm/hsim_wasm_test.js under Node.js, so the test
// exercises the exact call sequence the app uses. No DOM.

// Calls hsim_run (C API version 3) with heap-allocated strings and pointer arrays (ccall would put
// string arguments on the small wasm stack). `subprograms` is [{name, text}].
// `options.blockDeleteShown` (revision 4): "on" shows the block delete ON run when the engine checks
// both switch positions (block_delete "either"); anything else the OFF run (the engine default). Set
// on every run, so a previous run's choice never carries over. Display only.
// Returns {json, data}: the result JSON text and a COPY of the binary blob (an ArrayBuffer of its
// own, safe to transfer to another thread; the engine's memory is reused by the next run).
export function callHsimRun(mod, machine, job, program, subprograms, options = {}) {
  if (typeof mod._hsim_set_block_delete_shown === "function") mod._hsim_set_block_delete_shown(options.blockDeleteShown === "on" ? 1 : 0);
  const owned = [];
  const str = (s) => {
    const p = mod.stringToNewUTF8(s);
    owned.push(p);
    return p;
  };
  try {
    const m = str(machine);
    const j = str(job);
    const p = str(program);
    const n = subprograms.length;
    let names = 0;
    let texts = 0;
    if (n > 0) {
      names = mod._malloc(4 * n);
      owned.push(names);
      texts = mod._malloc(4 * n);
      owned.push(texts);
      subprograms.forEach((s, k) => {
        mod.setValue(names + 4 * k, str(s.name), "i32");
        mod.setValue(texts + 4 * k, str(s.text), "i32");
      });
    }
    const json = mod.UTF8ToString(mod._hsim_run(m, j, p, n, names, texts));
    const ptr = mod._hsim_result_data() >>> 0;
    const size = mod._hsim_result_data_size() >>> 0;
    // HEAPU8 is read after the run: memory growth during the run replaces the heap view.
    const data = size > 0 ? mod.HEAPU8.slice(ptr, ptr + size).buffer : new ArrayBuffer(0);
    return { json, data };
  } finally {
    mod._hsim_release();
    for (const p of owned) mod._free(p);
  }
}

// Calls hsim_retime (revision 1): the V8 cycle-time estimate of the last run again with operator
// overrides in percent (rapid 0 < r <= 100, feed 0 < f <= 200), without simulating again.
// Returns {json, data} like callHsimRun. Throws if the engine is older than revision 1.
export function callHsimRetime(mod, rapidPercent, feedPercent) {
  if (typeof mod._hsim_retime !== "function") throw new Error("engine has no hsim_retime (API revision 0)");
  try {
    const json = mod.UTF8ToString(mod._hsim_retime(rapidPercent, feedPercent));
    const ptr = mod._hsim_result_data() >>> 0;
    const size = mod._hsim_result_data_size() >>> 0;
    const data = size > 0 ? mod.HEAPU8.slice(ptr, ptr + size).buffer : new ArrayBuffer(0);
    return { json, data };
  } finally {
    mod._hsim_release();
  }
}

// Calls hsim_validate_setup (revision 3): reads the machine and job files with the engine's
// readers only (no program, no checks). Returns the parsed JSON {machine: {ok, error}, job: {ok,
// error}, setup}. Does not disturb the last hsim_run result. Throws if the engine is older than
// revision 3.
export function callHsimValidate(mod, machine, job) {
  if (typeof mod._hsim_validate_setup !== "function") throw new Error("engine has no hsim_validate_setup (API revision < 3)");
  const owned = [];
  try {
    const m = mod.stringToNewUTF8(machine || "");
    owned.push(m);
    const j = mod.stringToNewUTF8(job || "");
    owned.push(j);
    return JSON.parse(mod.UTF8ToString(mod._hsim_validate_setup(m, j)));
  } finally {
    for (const p of owned) mod._free(p);
  }
}

// Calls hsim_convert_setup (revision 4, RFC 0011 card C5a): the engine's proved conversion of a
// version 3 machine or job file to version 4. Returns the parsed JSON {ok, kind, converted, text,
// error}. Only an explicit request converts (the setup editor's download). Throws if the engine
// has no hsim_convert_setup.
export function callHsimConvert(mod, text) {
  if (typeof mod._hsim_convert_setup !== "function") throw new Error("engine has no hsim_convert_setup (API revision < 4)");
  const p = mod.stringToNewUTF8(text || "");
  try {
    return JSON.parse(mod.UTF8ToString(mod._hsim_convert_setup(p)));
  } finally {
    mod._free(p);
  }
}
