// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
//
// hsim Web Worker: loads the engine (WebAssembly, built from app/core_api/web) and runs
// hsim_run() off the UI thread. Fail closed: any load error, abort, or exception is reported as
// {ok: false}, which the UI shows as "cannot verify". Nothing leaves the machine.
import createHsimEngine from "./engine/hsim_engine.js";

let enginePromise = null;

function engine() {
  if (!enginePromise) enginePromise = createHsimEngine();
  return enginePromise;
}

self.onmessage = async (event) => {
  const { id, program, setup } = event.data;
  try {
    const mod = await engine();
    // Heap-allocate the inputs (ccall puts string arguments on the small wasm stack).
    const p = mod.stringToNewUTF8(program);
    const s = mod.stringToNewUTF8(setup);
    let json;
    try {
      json = mod.UTF8ToString(mod._hsim_run(p, s));
      mod._hsim_release();
    } finally {
      mod._free(p);
      mod._free(s);
    }
    self.postMessage({ id, ok: true, result: JSON.parse(json) });
  } catch (err) {
    // An abort leaves the module unusable: start a fresh instance next time.
    enginePromise = null;
    self.postMessage({ id, ok: false, error: String(err && err.message ? err.message : err) });
  }
};
