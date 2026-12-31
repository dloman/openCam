// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 The cam contributors
//
// hsim Web Worker: loads the engine (WebAssembly, built from app/core_api/web) and runs
// hsim_run() off the UI thread. Fail closed: any load error, abort, or exception is reported as
// {ok: false}, which the UI shows as "cannot verify". Nothing leaves the machine.
//
// Cancel: the UI terminates this worker (hsim_run is one synchronous call that cannot be
// interrupted) and starts a fresh one; a cancelled run never produces a result.
//
// Messages in:
//   {type: "run", id, machine, job, program, subprograms: [{name, text}], blockDeleteShown}
//                                         (type may be omitted; blockDeleteShown "on" | "off": the
//                                         block delete run shown when both are checked, revision 4)
//   {type: "retime", id, rapid, feed}    overrides in percent; re-estimates the last run's cycle time
//   {type: "validate", id, machine, job}  reads the two files with the engine readers only
//                                         (hsim_validate_setup, revision 3; the setup editor)
//   {type: "convert", id, text}           a version 3 setup file as version 4 (hsim_convert_setup,
//                                         revision 4; the setup editor's download)
// Messages out:
//   {id, kind: "progress", stage, fraction}    during a run (stage 0: loading the engine; 1..6 as
//                                              hsim_set_progress in hsim_api.h; fraction -1: unknown)
//   {id, kind: "result", ok: true, header, data, engineMs} or {id, kind: "result", ok: false, error}
//   {id, kind: "retime", ok: true, header, data} or {id, kind: "retime", ok: false, error}
//   {id, kind: "validate", ok: true, result} or {id, kind: "validate", ok: false, error}
//   {id, kind: "convert", ok: true, result} or {id, kind: "convert", ok: false, error}
// header: parsed result JSON; data: the binary blob as a transferred ArrayBuffer. engineMs is the
// wall-clock time of the run, for the UI's information only.
import createHsimEngine from "./engine/hsim_engine.js";
import { callHsimConvert, callHsimRetime, callHsimRun, callHsimValidate } from "./hsim_call.js";

let enginePromise = null;
let currentId = 0;
let progressPtr = 0;

function engine() {
  if (!enginePromise) {
    enginePromise = createHsimEngine().then((mod) => {
      // Progress callback (C API revision 1); older engines simply do not report progress.
      if (typeof mod._hsim_set_progress === "function" && typeof mod.addFunction === "function") {
        let last = 0;
        progressPtr = mod.addFunction((stage, fraction) => {
          // Throttle: stage changes always, fractions at most every 100 ms.
          const now = performance.now();
          if (fraction > 0 && fraction < 1 && now - last < 100) return;
          last = now;
          self.postMessage({ id: currentId, kind: "progress", stage, fraction });
        }, "vid");
        mod._hsim_set_progress(progressPtr);
      }
      return mod;
    });
  }
  return enginePromise;
}

self.onmessage = async (event) => {
  const msg = event.data;
  const { id } = msg;
  if (msg.type === "retime") {
    try {
      const mod = await engine();
      const { json, data } = callHsimRetime(mod, msg.rapid, msg.feed);
      self.postMessage({ id, kind: "retime", ok: true, header: JSON.parse(json), data }, [data]);
    } catch (err) {
      self.postMessage({ id, kind: "retime", ok: false, error: String(err && err.message ? err.message : err) });
    }
    return;
  }
  if (msg.type === "validate") {
    try {
      const mod = await engine();
      self.postMessage({ id, kind: "validate", ok: true, result: callHsimValidate(mod, msg.machine, msg.job) });
    } catch (err) {
      self.postMessage({ id, kind: "validate", ok: false, error: String(err && err.message ? err.message : err) });
    }
    return;
  }
  if (msg.type === "convert") {
    try {
      const mod = await engine();
      self.postMessage({ id, kind: "convert", ok: true, result: callHsimConvert(mod, msg.text) });
    } catch (err) {
      self.postMessage({ id, kind: "convert", ok: false, error: String(err && err.message ? err.message : err) });
    }
    return;
  }
  const { machine, job, program, subprograms, blockDeleteShown } = msg;
  currentId = id;
  try {
    self.postMessage({ id, kind: "progress", stage: 0, fraction: -1 });
    const mod = await engine();
    const t0 = performance.now();
    const { json, data } = callHsimRun(mod, machine, job, program, subprograms || [], { blockDeleteShown });
    const engineMs = performance.now() - t0;
    self.postMessage({ id, kind: "result", ok: true, header: JSON.parse(json), data, engineMs }, [data]);
  } catch (err) {
    // An abort leaves the module unusable: start a fresh instance next time.
    enginePromise = null;
    self.postMessage({ id, kind: "result", ok: false, error: String(err && err.message ? err.message : err) });
  }
};
