// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
//
// hsim Web Worker: loads the engine (WebAssembly, built from app/core_api/web) and runs
// hsim_run() off the UI thread. Fail closed: any load error, abort, or exception is reported as
// {ok: false}, which the UI shows as "cannot verify". Nothing leaves the machine.
//
// Message in:  {id, machine, job, program, subprograms: [{name, text}]}  (all strings)
// Message out: {id, ok: true, header, data} (header: parsed result JSON; data: the binary blob as
//              a transferred ArrayBuffer) or {id, ok: false, error}
import createHsimEngine from "./engine/hsim_engine.js";
import { callHsimRun } from "./hsim_call.js";

let enginePromise = null;

function engine() {
  if (!enginePromise) enginePromise = createHsimEngine();
  return enginePromise;
}

self.onmessage = async (event) => {
  const { id, machine, job, program, subprograms } = event.data;
  try {
    const mod = await engine();
    const { json, data } = callHsimRun(mod, machine, job, program, subprograms || []);
    self.postMessage({ id, ok: true, header: JSON.parse(json), data }, [data]);
  } catch (err) {
    // An abort leaves the module unusable: start a fresh instance next time.
    enginePromise = null;
    self.postMessage({ id, ok: false, error: String(err && err.message ? err.message : err) });
  }
};
